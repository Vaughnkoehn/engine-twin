// Minimal Modbus TCP client (function 3 read holding, function 6 write single) that polls on a
// background thread, so the scan never waits on the network. Works on macOS, Linux and Windows.
#pragma once
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "ws2_32.lib")
typedef SOCKET sock_t;
#define SOCK_BAD INVALID_SOCKET
#define sock_close closesocket
#else
#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
typedef int sock_t;
#define SOCK_BAD (-1)
#define sock_close close
#endif

class ModbusLink {
 public:
  ModbusLink(std::string host, int port, uint8_t unit = 1) : host_(std::move(host)), port_(port), unit_(unit) {}
  void start() {
#ifdef _WIN32
    WSADATA w; WSAStartup(MAKEWORD(2, 2), &w);
#endif
    std::thread([this] { loop(); }).detach();
  }
  bool ok() const { return ok_; }
  // Documentation style addresses (40009) are accepted: 40001 is offset 0.
  static uint16_t off(uint16_t a) { return a >= 40001 ? a - 40001 : a; }
  // Returns the last polled value and registers the address for polling.
  int32_t read(uint16_t addr) {
    addr = off(addr);
    std::lock_guard<std::mutex> g(m_);
    want_.insert(addr);
    auto it = cache_.find(addr);
    return it == cache_.end() ? 0 : it->second;
  }
  void write(uint16_t addr, uint16_t v) {
    addr = off(addr);
    std::lock_guard<std::mutex> g(m_);
    pend_[addr] = v;  // latest value wins, sent on the next poll cycle
  }

 private:
  std::string host_; int port_; uint8_t unit_;
  std::mutex m_;
  std::set<uint16_t> want_;
  std::map<uint16_t, uint16_t> cache_, pend_;
  std::atomic<bool> ok_{false};
  uint16_t tid_ = 0;

  static bool sendAll(sock_t s, const uint8_t* p, size_t n) {
    while (n) { int k = (int)send(s, (const char*)p, (int)n, 0); if (k <= 0) return false; p += k; n -= (size_t)k; }
    return true;
  }
  static bool recvAll(sock_t s, uint8_t* p, size_t n) {
    while (n) { int k = (int)recv(s, (char*)p, (int)n, 0); if (k <= 0) return false; p += k; n -= (size_t)k; }
    return true;
  }
  // One request/response. pdu is function + data. Returns the response PDU, empty on failure.
  std::vector<uint8_t> txn(sock_t s, const std::vector<uint8_t>& pdu) {
    uint16_t id = ++tid_, len = (uint16_t)(pdu.size() + 1);
    std::vector<uint8_t> f = {(uint8_t)(id >> 8), (uint8_t)id, 0, 0, (uint8_t)(len >> 8), (uint8_t)len, unit_};
    f.insert(f.end(), pdu.begin(), pdu.end());
    if (!sendAll(s, f.data(), f.size())) return {};
    uint8_t h[7];
    if (!recvAll(s, h, 7)) return {};
    size_t rl = (size_t)((h[4] << 8) | h[5]);
    if (rl < 2 || rl > 260) return {};
    std::vector<uint8_t> r(rl - 1);
    if (!recvAll(s, r.data(), r.size())) return {};
    if (r[0] & 0x80) return {};  // exception response
    return r;
  }
  sock_t dial() {
    struct addrinfo hints, *res = nullptr;
    memset(&hints, 0, sizeof hints); hints.ai_family = AF_UNSPEC; hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(host_.c_str(), std::to_string(port_).c_str(), &hints, &res) != 0 || !res) return SOCK_BAD;
    sock_t s = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (s != SOCK_BAD) {
#ifdef _WIN32
      DWORD tv = 500; setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tv, sizeof tv);
#else
      struct timeval tv = {0, 500000}; setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
#endif
      int one = 1; setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char*)&one, sizeof one);
      if (connect(s, res->ai_addr, (int)res->ai_addrlen) != 0) { sock_close(s); s = SOCK_BAD; }
    }
    freeaddrinfo(res);
    return s;
  }
  void loop() {
    sock_t s = SOCK_BAD;
    while (true) {
      if (s == SOCK_BAD) {
        s = dial();
        if (s == SOCK_BAD) { ok_ = false; std::this_thread::sleep_for(std::chrono::seconds(1)); continue; }
      }
      std::set<uint16_t> want; std::map<uint16_t, uint16_t> pend;
      { std::lock_guard<std::mutex> g(m_); want = want_; pend.swap(pend_); }
      bool good = true;
      for (auto& kv : pend) {
        auto r = txn(s, {6, (uint8_t)(kv.first >> 8), (uint8_t)kv.first, (uint8_t)(kv.second >> 8), (uint8_t)kv.second});
        if (r.empty()) { good = false; break; }
      }
      for (uint16_t a : want) {
        if (!good) break;
        auto r = txn(s, {3, (uint8_t)(a >> 8), (uint8_t)a, 0, 1});
        if (r.size() < 4) { good = false; break; }
        std::lock_guard<std::mutex> g(m_);
        cache_[a] = (uint16_t)((r[2] << 8) | r[3]);
      }
      ok_ = good;
      if (!good) { sock_close(s); s = SOCK_BAD; }
      std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
  }
};
