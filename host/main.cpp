// Engine Twin host: runs the real espLadder C scan engine on a PC and fakes the board's HTTP API,
// so the espLadder editor sees it as a device. Pins are virtual (set/read over /twin/*),
// and the "modbus" library talks Modbus TCP to the engine sim.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "httplib.h"
#include "ladder_vm.h"
#include "modbus_client.h"

static const char* FW_VERSION = "0.2.25";
static std::mutex g_lock;
static LvmProgram g_prog;
static bool g_progValid = false;
static int32_t g_dt[LVM_DT_SIZE];
static LvmRuntime g_rt;
static bool g_running = false;
static uint32_t g_crc = 0, g_scans = 0, g_scanUs = 0, g_scanMaxUs = 0;
static std::string g_progName;
static std::vector<LvmForce> g_forces;
static bool g_forcesOn = true;
static std::string g_project;           // stored project copy (opaque bytes)
static uint8_t g_vin[256], g_vout[256];  // virtual pins
static ModbusLink* g_mb = nullptr;
static int32_t g_ain[40];                 // simulated ADC counts per GPIO (0..4095), set by the sim through /twin/pin ("a <gpio> <raw>")
static int g_libKind[LVM_MAX_LIB], g_libPin[LVM_MAX_LIB];   // 0 modbus, 1 ain (espLadder analog input library)

static uint32_t micros32() {
  using namespace std::chrono;
  return (uint32_t)duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
}

// ---- library hooks (the generated lib_glue.cpp on the board; here a built-in "modbus" library) ----
// fn 0: read(addr) -> register value   fn 1: write(addr, value)   fn 2: link ok (1/0)
int lvm_lib_attach(int i, const LvmLib* l) {
  if (i < 0 || i >= LVM_MAX_LIB) return LVM_E_LIBMISSING;
  if (strcmp(l->name, "modbus") == 0) { g_libKind[i] = 0; return 0; }
  if (strcmp(l->name, "ain") == 0) { g_libKind[i] = 1; g_libPin[i] = l->args[0]; return 0; }   // args: pin, samples, atten
  return LVM_E_LIBMISSING;
}
void lvm_lib_detach(void) {}
void lvm_lib_post(void) {}
void lvm_lib_call(int inst, int fn, const LvmArg* a, int n, int32_t* ret) {
  if (inst >= 0 && inst < LVM_MAX_LIB && g_libKind[inst] == 1) {
    // AIN_RAW (0), AIN_MV (1), AIN_SCALE (2, float result, float args as raw bits)
    // called from the scan thread, which already holds g_lock
    int pin = g_libPin[inst]; int32_t raw = (pin >= 0 && pin < 40) ? g_ain[pin] : 0;
    if (fn == 0) *ret = raw;
    else if (fn == 1) *ret = (int32_t)(raw * 3100.0f / 4095.0f);          // about 3.1 V full scale at the default range
    else if (fn == 2 && n >= 4) {
      auto F = [&](int k) { float f; memcpy(&f, &a[k].i, 4); return f; };
      float lo = F(0), hi = F(1), elo = F(2), ehi = F(3), v;
      if (hi == lo) v = elo; else { float x = ((float)raw - lo) / (hi - lo); if (x < 0) x = 0; if (x > 1) x = 1; v = elo + x * (ehi - elo); }
      memcpy(ret, &v, 4);
    }
    return;
  }
  if (!g_mb) { if (fn == 2) *ret = 0; return; }
  if (fn == 0 && n >= 1) *ret = g_mb->read((uint16_t)a[0].i);
  else if (fn == 1 && n >= 2) g_mb->write((uint16_t)a[0].i, (uint16_t)a[1].i);
  else if (fn == 2) *ret = g_mb->ok() ? 1 : 0;
}

// ---- helpers ----
static std::string toHex(const uint8_t* p, size_t n) {
  static const char* d = "0123456789abcdef";
  std::string s; s.reserve(n * 2);
  for (size_t i = 0; i < n; i++) { s += d[p[i] >> 4]; s += d[p[i] & 15]; }
  return s;
}
static std::vector<uint8_t> fromHex(const std::string& h) {
  std::vector<uint8_t> v;
  for (size_t i = 0; i + 1 < h.size(); i += 2) v.push_back((uint8_t)strtol(h.substr(i, 2).c_str(), nullptr, 16));
  return v;
}
static std::string trim(const std::string& s) {
  size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
  return a == std::string::npos ? "" : s.substr(a, b - a + 1);
}
// Multipart body -> file bytes (same approach as the JS mock).
static bool multipartFile(const std::string& b, std::string& out) {
  size_t a = b.find("\r\n\r\n"), z = b.rfind("\r\n--");
  if (a == std::string::npos || z == std::string::npos || z < a) return false;
  out = b.substr(a + 4, z - (a + 4));
  return true;
}
static bool parseForces(const std::string& body) {
  std::vector<LvmForce> nf; bool on = true;
  std::istringstream ss(body); std::string raw;
  while (std::getline(ss, raw)) {
    std::string ln = trim(raw);
    if (ln.empty() || ln[0] == '#') continue;
    int a; long b;
    if (sscanf(ln.c_str(), "on %d", &a) == 1) { on = a != 0; continue; }
    if (sscanf(ln.c_str(), "f %d %ld", &a, &b) != 2) return false;
    if (a < 0 || a >= LVM_DT_SIZE || nf.size() >= LVM_MAX_FORCE) return false;
    nf.push_back({(uint16_t)a, (int32_t)b});
  }
  g_forces = nf; g_forcesOn = on;
  return true;
}

// ---- scan thread ----
static void scanLoop() {
  auto last = std::chrono::steady_clock::now();
  while (true) {
    int period = 10;
    {
      std::lock_guard<std::mutex> g(g_lock);
      if (g_running && g_progValid) {
        period = g_prog.scanMs ? g_prog.scanMs : 10;
        auto now = std::chrono::steady_clock::now();
        uint32_t elapsed = (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(now - last).count();
        last = now;
        if (elapsed > 1000) elapsed = g_prog.scanMs;
        uint32_t t0 = micros32();
        for (int i = 0; i < g_prog.nIn; i++) {
          int v = g_vin[g_prog.in[i].pin];
          g_dt[g_prog.in[i].slot] = (g_prog.in[i].invert ? !v : v) ? 1 : 0;
        }
        if (g_forcesOn && !g_forces.empty()) lvm_apply_forces(g_dt, g_forces.data(), (int)g_forces.size(), g_prog.nSlots);
        lvm_scan(&g_prog, g_dt, &g_rt, elapsed);
        if (g_forcesOn && !g_forces.empty()) lvm_apply_forces(g_dt, g_forces.data(), (int)g_forces.size(), g_prog.nSlots);
        for (int i = 0; i < g_prog.nOut; i++) {
          int v = g_dt[g_prog.out[i].slot] ? 1 : 0;
          g_vout[g_prog.out[i].pin] = (g_prog.out[i].invert ? !v : v) ? 1 : 0;
        }
        lvm_lib_post();
        g_scanUs = micros32() - t0;
        if (g_scanUs > g_scanMaxUs) g_scanMaxUs = g_scanUs;
        for (int i = 0; i < g_prog.nDev; i++) {
          switch (g_prog.dev[i].src) {
            case 0: g_dt[g_prog.dev[i].slot] = (int32_t)g_scanUs; break;
            case 1: g_dt[g_prog.dev[i].slot] = (int32_t)g_scanMaxUs; break;
            default: break;
          }
        }
        g_scans++;
      } else {
        last = std::chrono::steady_clock::now();
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(period));
  }
}

static bool loadProgram(const std::vector<uint8_t>& b, bool keep, std::string& err) {
  LvmProgram np;
  int e = lvm_parse(b.data(), b.size(), &np);
  if (!e) e = lvm_libs_attach(&np);
  if (e) { char m[64]; snprintf(m, sizeof m, "package error %d", e); err = m; if (e != LVM_E_LIBMISSING && e != LVM_E_LIBHASH) lvm_free(&np); return false; }
  std::lock_guard<std::mutex> g(g_lock);
  int oldSlots = g_progValid ? g_prog.nSlots : 0;
  if (g_progValid) lvm_free(&g_prog);
  g_prog = np;
  if (keep && oldSlots) lvm_keep(&g_prog, g_dt, &g_rt, oldSlots); else lvm_reset(&g_prog, g_dt, &g_rt);
  g_progValid = true;
  g_crc = lvm_crc32(b.data(), b.size() >= 4 ? b.size() - 4 : 0);
  g_project.clear();  // a new program drops the stored project copy, like the board
  return true;
}

int main(int argc, char** argv) {
  int port = 9092; std::string mbHost = "127.0.0.1"; int mbPort = 5020; std::string name = "EngineTwin";
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a == "--port" && i + 1 < argc) port = atoi(argv[++i]);
    else if (a == "--modbus-host" && i + 1 < argc) mbHost = argv[++i];
    else if (a == "--modbus-port" && i + 1 < argc) mbPort = atoi(argv[++i]);
    else if (a == "--name" && i + 1 < argc) name = argv[++i];
    else { printf("usage: engine-twin [--port 9092] [--modbus-host 127.0.0.1] [--modbus-port 5020] [--name EngineTwin]\n"); return a == "--help" ? 0 : 2; }
  }
  lvm_set_clock(micros32);
  static ModbusLink mb(mbHost, mbPort);
  g_mb = &mb;
  mb.start();
  std::thread(scanLoop).detach();

  httplib::Server svr;
  svr.set_default_headers({{"Access-Control-Allow-Origin", "*"}, {"Access-Control-Allow-Private-Network", "true"},
                           {"Access-Control-Allow-Headers", "*"}, {"Access-Control-Allow-Methods", "GET, POST, OPTIONS"}});
  svr.Options(".*", [](const httplib::Request&, httplib::Response& r) { r.status = 204; });
  auto json = [](httplib::Response& r, int code, const std::string& s) { r.status = code; r.set_content(s, "application/json"); };
  auto ok = [&](httplib::Response& r) { json(r, 200, "{\"ok\":true}"); };
  auto err = [&](httplib::Response& r, const std::string& m) { json(r, 400, "{\"ok\":false,\"err\":\"" + m + "\"}"); };
  // POST helper: hands the raw body (multipart left intact) to fn.
  auto post = [&](const char* path, std::function<void(const httplib::Request&, const std::string&, httplib::Response&)> fn) {
    svr.Post(path, [fn](const httplib::Request& req, httplib::Response& res, const httplib::ContentReader& cr) {
      std::string body;
      cr([&](const char* d, size_t n) { body.append(d, n); return true; });
      fn(req, body, res);
    });
  };

  svr.Get("/api/info", [&](const httplib::Request&, httplib::Response& r) {
    std::lock_guard<std::mutex> g(g_lock);
    std::ostringstream o;
    o << "{\"app\":\"espLadder\",\"bin\":true,\"name\":\"" << name << "\",\"fw\":\"" << FW_VERSION << "\",\"proj\":" << g_project.size()
      << ",\"fsFree\":900000,\"ed\":0,\"board\":\"engine-twin\",\"chip\":\"DESKTOP\",\"ip\":\"127.0.0.1\",\"ap\":false,\"apmode\":0,"
      << "\"apssid\":\"\",\"apip\":\"\",\"host\":\"engine-twin\",\"libs\":{},\"otaPass\":false,\"mqtt\":{\"on\":false,\"connected\":false},"
      << "\"run\":" << (g_running ? "true" : "false") << ",\"hasProgram\":" << (g_progValid ? "true" : "false")
      << ",\"prog\":\"" << g_progName << "\",\"scanMs\":" << (g_progValid ? g_prog.scanMs : 0) << ",\"forces\":" << g_forces.size()
      << ",\"forcesOn\":" << (g_forcesOn ? "true" : "false") << ",\"crc\":" << g_crc << ",\"mac\":\"00:00:00:00:00:00\",\"freeHeap\":1000000}";
    json(r, 200, o.str());
  });
  svr.Get("/api/state", [&](const httplib::Request&, httplib::Response& r) {
    std::lock_guard<std::mutex> g(g_lock);
    int n = g_progValid ? g_prog.nSlots : 0;
    std::ostringstream o;
    o << "{\"run\":" << (g_running ? "true" : "false") << ",\"scanUs\":" << g_scanUs << ",\"scanMaxUs\":" << g_scanMaxUs << ",\"avgUs\":" << g_scanUs
      << ",\"over\":0,\"pus\":[],\"pmax\":[],\"scans\":" << g_scans << ",\"n\":" << n << ",\"data\":\"" << toHex((const uint8_t*)g_dt, (size_t)n * 4) << "\"}";
    json(r, 200, o.str());
  });
  post("/api/program", [&](const httplib::Request& q, const std::string& body, httplib::Response& r) {
    std::string e; bool keep = q.get_param_value("keep") == "1";
    if (!loadProgram(fromHex(trim(body)), keep, e)) return err(r, e);
    if (q.has_param("name")) g_progName = q.get_param_value("name").substr(0, 32);
    json(r, 200, "{\"ok\":true,\"crc\":" + std::to_string(g_crc) + ",\"keep\":" + (keep ? "true" : "false") + "}");
  });
  post("/api/programbin", [&](const httplib::Request& q, const std::string& body, httplib::Response& r) {
    std::string f, e; bool keep = q.get_param_value("keep") == "1";
    if (!multipartFile(body, f)) return err(r, "no file");
    if (!loadProgram(std::vector<uint8_t>(f.begin(), f.end()), keep, e)) return err(r, e);
    if (q.has_param("name")) g_progName = q.get_param_value("name").substr(0, 32);
    json(r, 200, "{\"ok\":true,\"crc\":" + std::to_string(g_crc) + ",\"keep\":" + (keep ? "true" : "false") + "}");
  });
  post("/api/run", [&](const httplib::Request&, const std::string& body, httplib::Response& r) {
    std::lock_guard<std::mutex> g(g_lock);
    g_running = !body.empty() && body[0] == '1' && g_progValid;
    json(r, 200, std::string("{\"ok\":true,\"run\":") + (g_running ? "true" : "false") + "}");
  });
  post("/api/restart", [&](const httplib::Request&, const std::string&, httplib::Response& r) {
    std::lock_guard<std::mutex> g(g_lock);
    if (g_progValid) lvm_reset(&g_prog, g_dt, &g_rt);
    json(r, 200, "{\"ok\":true,\"rebooting\":true}");
  });
  post("/api/set", [&](const httplib::Request&, const std::string& body, httplib::Response& r) {
    std::lock_guard<std::mutex> g(g_lock);
    int slot; long v;
    if (sscanf(trim(body).c_str(), "%d %ld", &slot, &v) != 2 || !g_progValid || slot < 0 || slot >= LVM_DT_SIZE) return err(r, "no such slot");
    for (int i = 0; i < g_prog.nIn; i++) if (g_prog.in[i].slot == slot) return err(r, "input or device slot");
    for (int i = 0; i < g_prog.nDev; i++) if (g_prog.dev[i].slot == slot) return err(r, "input or device slot");
    g_dt[slot] = (int32_t)v;
    ok(r);
  });
  svr.Get("/api/force", [&](const httplib::Request&, httplib::Response& r) {
    std::lock_guard<std::mutex> g(g_lock);
    std::string s = std::string("on ") + (g_forcesOn ? "1" : "0") + "\n";
    for (auto& f : g_forces) s += "f " + std::to_string(f.slot) + " " + std::to_string(f.value) + "\n";
    r.set_content(s, "text/plain");
  });
  post("/api/force", [&](const httplib::Request&, const std::string& body, httplib::Response& r) {
    std::lock_guard<std::mutex> g(g_lock);
    if (!parseForces(body)) return err(r, "bad force list");
    json(r, 200, "{\"ok\":true,\"forces\":" + std::to_string(g_forces.size()) + ",\"forcesOn\":" + (g_forcesOn ? "true" : "false") + "}");
  });
  svr.Get("/api/project", [&](const httplib::Request&, httplib::Response& r) {
    std::lock_guard<std::mutex> g(g_lock);
    if (g_project.empty()) return json(r, 404, "{\"ok\":false,\"err\":\"none\"}");
    r.set_content(g_project, "application/octet-stream");
  });
  post("/api/project", [&](const httplib::Request&, const std::string& body, httplib::Response& r) {
    std::string f;
    if (!multipartFile(body, f)) return err(r, "no data");
    std::lock_guard<std::mutex> g(g_lock);
    g_project = f;
    json(r, 200, "{\"ok\":true,\"bytes\":" + std::to_string(f.size()) + ",\"fsFree\":900000}");
  });
  // Features a desktop twin does not have: answer politely so the editor shows a clear message.
  for (const char* p : {"/api/trend", "/api/ota", "/api/editor", "/api/otapass", "/api/mqttmap", "/api/mqtttpl"}) {
    post(p, [&](const httplib::Request&, const std::string&, httplib::Response& r) { err(r, "not supported by Engine Twin"); });
  }
  svr.Get("/api/trend", [&](const httplib::Request&, httplib::Response& r) {
    json(r, 200, "{\"state\":0,\"nch\":0,\"every\":1,\"got\":0,\"cap\":0,\"n\":0,\"trig\":-1,\"first\":0,\"from\":0,\"written\":0}");
  });
  svr.Get("/api/ap", [&](const httplib::Request&, httplib::Response& r) {
    json(r, 200, "{\"mode\":0,\"ssid\":\"\",\"ip\":\"\",\"host\":\"engine-twin\",\"fixed\":false,\"hasPass\":false,\"joined\":true,\"defaultSsid\":\"\",\"activeIp\":\"127.0.0.1\"}");
  });
  svr.Get("/api/mqtt", [&](const httplib::Request&, httplib::Response& r) {
    json(r, 200, "{\"enabled\":false,\"connected\":false,\"wifi\":true,\"err\":-99,\"base\":\"\"}");
  });
  post("/api/mqtt", [&](const httplib::Request&, const std::string&, httplib::Response& r) { err(r, "not supported by Engine Twin"); });
  post("/api/ap", [&](const httplib::Request&, const std::string&, httplib::Response& r) { err(r, "not supported by Engine Twin"); });

  // ---- twin side: the engine sim reads outputs and drives inputs through these ----
  svr.Get("/twin/pins", [&](const httplib::Request&, httplib::Response& r) {
    std::lock_guard<std::mutex> g(g_lock);
    std::ostringstream o; o << "{\"in\":{";
    bool f = true;
    for (int i = 0; i < 256; i++) if (g_vin[i]) { o << (f ? "" : ",") << "\"" << i << "\":1"; f = false; }
    o << "},\"out\":{"; f = true;
    for (int i = 0; i < 256; i++) if (g_vout[i]) { o << (f ? "" : ",") << "\"" << i << "\":1"; f = false; }
    o << "},\"ain\":{"; f = true;
    for (int i = 0; i < 40; i++) if (g_ain[i]) { o << (f ? "" : ",") << "\"" << i << "\":" << g_ain[i]; f = false; }
    o << "},\"modbus\":" << (mb.ok() ? "true" : "false") << "}";
    json(r, 200, o.str());
  });
  // body lines: "<pin> <0|1>"
  post("/twin/pin", [&](const httplib::Request&, const std::string& body, httplib::Response& r) {
    std::lock_guard<std::mutex> g(g_lock);
    std::istringstream ss(body); std::string ln;
    while (std::getline(ss, ln)) {
      int p, v;
      if (ln.size() > 2 && ln[0] == 'a' && sscanf(ln.c_str() + 1, "%d %d", &p, &v) == 2) { if (p >= 0 && p < 40) g_ain[p] = v < 0 ? 0 : v > 4095 ? 4095 : v; }
      else if (sscanf(ln.c_str(), "%d %d", &p, &v) == 2 && p >= 0 && p < 256) g_vin[p] = v ? 1 : 0;
    }
    ok(r);
  });

  printf("Engine Twin listening on http://127.0.0.1:%d (modbus -> %s:%d)\n", port, mbHost.c_str(), mbPort);
  fflush(stdout);
  if (!svr.listen("127.0.0.1", port)) { fprintf(stderr, "cannot listen on port %d\n", port); return 1; }
  return 0;
}
