#!/usr/bin/env python3
"""Engine Twin sim: a Cummins NT 855 + Altronic CD200 stand-in. Standard library only. Physics lives in engine_model.py.

- Modbus TCP server (default port 5020, unit id ignored) exposing the CD200 registers.
- Physics: throttle actuator -> RPM (first order lag) -> oil pressure, coolant temp.
- Bridge to the Engine Twin host over HTTP: reads the ladder's output pins (throttle open/close),
  drives input pins (engine running, alarms).
- Fault control: http://127.0.0.1:5021/fault?name=nowater|foulhx|lowoil|stall|clear
"""
import argparse, asyncio, json, os, struct, threading, time, urllib.request
from engine_model import EngineModel, FAULTS
from http.server import BaseHTTPRequestHandler, HTTPServer

# Register map (zero based offsets; 40009 in CD200 docs is offset 8)
WELL_F = 60.0
R_RPM, R_OILP, R_COOL, R_VOLTS, R_RUN, R_THR = 8, 9, 10, 11, 12, 13
R_AMPS, R_STATE, R_VAC, R_FAULTS = 14, 15, 16, 17     # battery amps x10 (two's complement), state bits, manifold vacuum inHg x10, fault bits
STATE_STARTER, STATE_IGN, STATE_FUEL, STATE_RUN = 1, 2, 4, 8
# Virtual pins on the twin host (change here and in the ladder together)
PIN_OPEN, PIN_CLOSE = 25, 26          # outputs from the ladder: throttle actuator open / close
PIN_START, PIN_FUEL, PIN_IGN = 27, 28, 29   # outputs from the ladder: starter relay, gas valve, CD200 ignition power
PIN_RUNNING, PIN_HITEMP, PIN_LOWOIL = 32, 33, 34   # inputs to the ladder
PIN_GLEAD, PIN_PSTART, PIN_KILL, PIN_OVR = 18, 23, 22, 21   # inputs to the ladder: CD200 G lead grounded, start pushbutton, kill knob pulled, G lead override on

# Wiring: each sim signal is a "terminal" that you connect to any ESP32 pin (GPIO number). The 3D page's ESP32 Pins tab edits this
# through /wiring on the control port. "from" = the ladder drives it (ESP32 output), "to" = the sim drives it (ESP32 input).
# The default is the old fixed numbers above. Saved in sim/wiring.json.
TERMINALS = [  # key, label, direction, default GPIO
    ("open", "Throttle actuator open", "from", PIN_OPEN), ("close", "Throttle actuator close", "from", PIN_CLOSE),
    ("start", "Starter relay", "from", PIN_START), ("fuel", "Gas valve", "from", PIN_FUEL), ("ign", "CD200 ignition power (not used)", "from", PIN_IGN),
    ("ain_oil", "Oil pressure 4-20 mA", "analog", 36), ("ain_water", "Water temperature 4-20 mA", "analog", 39), ("ain_vac", "Manifold vacuum 4-20 mA", "analog", 35),
    ("rs485_tx", "RS-485 TX to the CD200", "serial", 17), ("rs485_rx", "RS-485 RX from the CD200", "serial", 16), ("rs485_de", "RS-485 direction (DE and RE)", "serial", 4),
    ("running", "Engine running", "to", PIN_RUNNING), ("hitemp", "High coolant temp", "to", PIN_HITEMP), ("lowoil", "Low oil pressure", "to", PIN_LOWOIL),
    ("glead", "CD200 G lead grounded", "to", PIN_GLEAD), ("pstart", "Start pushbutton", "to", PIN_PSTART), ("kill", "Kill knob pulled", "to", PIN_KILL), ("ovr", "Murphy override on", "to", PIN_OVR),
]
WIRING_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "wiring.json")
WIRING = {k: d for k, _, _, d in TERMINALS}
wlock = threading.Lock()

def wiring_load():
    try:
        with open(WIRING_FILE) as f: saved = json.load(f)
        for k in WIRING:
            if k in saved and (saved[k] is None or isinstance(saved[k], int)): WIRING[k] = saved[k]
    except Exception:
        pass

def wiring_save():
    try:
        with open(WIRING_FILE, "w") as f: json.dump(WIRING, f, indent=1)
    except Exception:
        pass

def wiring_set(k, gpio):
    """Returns an error text or None. gpio None = unwired."""
    if k not in WIRING: return "unknown terminal " + str(k)
    if gpio is not None:
        if not (0 <= gpio <= 39): return "GPIO must be 0 to 39"
        if k in ANALOG and gpio not in (32, 33, 34, 35, 36, 39): return "GPIO %d is not an ADC1 pin (use 32 to 36 or 39, ADC2 does not work with WiFi)" % gpio
        for k2, g2 in WIRING.items():
            if k2 != k and g2 == gpio: return "GPIO %d is already wired to %s" % (gpio, k2)
    with wlock: WIRING[k] = gpio; wiring_save()
    return None

# 4-20 mA transmitters read across a 150 ohm resistor (0.6 to 3.0 V) on an ESP32 ADC1 pin at the 3.1 V range (4095 counts).
# The ranges are ASSUMED (tell the owner the real transmitter ranges): key, low, high, unit.
ANALOG = {"ain_oil": (0.0, 100.0, "psi"), "ain_water": (0.0, 250.0, "F"), "ain_vac": (0.0, 30.0, "inHg")}
SHUNT_OHMS, ADC_FULL_V = 150.0, 3.1
def ma_to_raw(ma): return int(max(0.0, min(4095.0, ma * 0.001 * SHUNT_OHMS / ADC_FULL_V * 4095.0)))
def analog_ma(k, val):
    lo, hi, _ = ANALOG[k]; return 4.0 + 16.0 * max(0.0, min(1.0, (val - lo) / (hi - lo)))

STATE_GLEAD, STATE_KILL, STATE_OVR, STATE_PSTART = 16, 32, 64, 128   # more bits in the state register

regs = [0] * 128
lock = threading.Lock()
faults = set()
panel = {"kill": False, "override": False, "start": False}   # panel controls on the real engine: kill knob (G lead), override toggle (bypasses the Murphy gauge switches), start pushbutton
last = {}                              # latest model snapshot and inputs, served on /fault for the 3D page

class Engine:
    """Thin wrapper over engine_model.EngineModel. auto=True keeps the old behavior (the engine is simply running, a perfect start
    system restarts it after a fault clears); auto=False is the real thing: the ladder must crank, open the gas and switch the ignition on."""
    def __init__(self, auto=True, cold=False):
        self.m = EngineModel(cold=cold)
        if not cold: self.m.cool = 140.0
        self.auto = auto
        if auto:                                   # start already running, as the old sim did
            self.m.thr = max(self.m.thr, 5.0)        # throttle at 0 shuts the plate (owner), so the already-running engine starts with the throttle just open
            for _ in range(int(6.0 / 0.02)):
                self.m.step(0.02, {"starter": self.m.rpm < 450.0, "ign": True, "fuel": True, "override": True, "faults": set()})
        self.inp = {}
    @property
    def rpm(self): return self.m.rpm
    @property
    def cool(self): return self.m.cool
    @property
    def oil(self): return self.m.oil
    @property
    def thr(self): return self.m.thr
    def step(self, dt, opening, closing, start=False, fuel=False, ign=False):
        ovr = panel["override"]
        if self.auto:                              # perfect start system: it holds the override while it cranks, and does not fight the kill knob
            start = self.m.rpm < 300.0 and "stall" not in faults and not panel["kill"]; fuel = True; ign = True; ovr = True
        self.inp = {"starter": start, "ign": ign, "fuel": fuel, "thr_open": opening, "thr_close": closing, "faults": set(faults),
                    "kill": panel["kill"], "override": ovr, "pstart": panel["start"]}
        self.m.step(dt, self.inp)

FAULT_BITS = {n: 1 << k for k, n in enumerate(FAULTS)}

def publish(e):
    snap = e.m.snapshot()
    with lock:
        regs[R_RPM] = int(e.rpm)
        regs[R_OILP] = int(e.oil * 10)
        regs[R_COOL] = int(e.cool * 10)
        regs[R_VOLTS] = int(max(0.0, snap["v_batt"]) * 10)
        regs[R_RUN] = 1 if e.rpm > 400 else 0
        regs[R_THR] = int(e.thr * 10)
        regs[R_AMPS] = int(round(snap["i_batt"] * 10)) & 0xFFFF
        regs[R_STATE] = (STATE_STARTER if snap["contacts"] else 0) | (STATE_IGN if snap["ign_ok"] else 0) | (STATE_FUEL if snap["fuel_ok"] else 0) | (STATE_RUN if e.rpm > 400 else 0) | (STATE_GLEAD if snap["g_lead"] else 0) | (STATE_KILL if panel["kill"] else 0) | (STATE_OVR if snap["override"] else 0) | (STATE_PSTART if panel["start"] else 0)
        regs[R_VAC] = int(snap["vac_inhg"] * 10)
        regs[R_FAULTS] = sum(FAULT_BITS[n] for n in faults if n in FAULT_BITS)
        last.clear(); last.update(snap); last["inputs"] = {k: v for k, v in e.inp.items() if k != "faults"}

def http(url, data=None):
    req = urllib.request.Request(url, data=data.encode() if data else None)
    with urllib.request.urlopen(req, timeout=1) as r:
        return r.read().decode()

def physics_loop(host_url, hz=20, auto=True, cold=False):
    e = Engine(auto=auto, cold=cold); dt = 1.0 / hz; link_ok = None
    lastW = {}
    while True:
        t0 = time.time()
        opening = closing = start = fuel = ign = False
        try:
            pins = json.loads(http(host_url + "/twin/pins"))
            out = pins["out"]
            with wlock: W = dict(WIRING)
            on = lambda k: W[k] is not None and out.get(str(W[k]), 0) == 1
            opening, closing, start, fuel, ign = on("open"), on("close"), on("start"), on("fuel"), on("ign")
            e.step(dt, opening, closing, start, fuel, ign); publish(e)
            sig = [("running", e.rpm > 400), ("hitemp", e.cool > 210), ("lowoil", e.rpm > 400 and e.oil < 15), ("glead", e.m.g_lead),
                   ("pstart", panel["start"]), ("kill", panel["kill"]), ("ovr", e.m.override)]
            body = "".join("%d %d\n" % (W[k], 1 if v else 0) for k, v in sig if W[k] is not None)
            body += "".join("%d 0\n" % lastW[k] for k, v in sig if lastW.get(k) is not None and lastW[k] != W[k])   # a signal that was rewired releases its old pin
            vals = {"ain_oil": e.oil, "ain_water": e.cool, "ain_vac": regs[R_VAC] / 10.0}
            body += "".join("a%d %d\n" % (W[k], ma_to_raw(analog_ma(k, v))) for k, v in vals.items() if W[k] is not None)
            body += "".join("a%d 0\n" % lastW[k] for k in vals if lastW.get(k) is not None and lastW[k] != W[k])
            lastW.update(W)
            http(host_url + "/twin/pin", body)
            if link_ok is not True: print("host link up"); link_ok = True
        except Exception:
            if link_ok is not False: print("waiting for twin host at", host_url); link_ok = False
            e.step(dt, False, False, False, False, False); publish(e)
        time.sleep(max(0.0, dt - (time.time() - t0)))

async def modbus_client(reader, writer):
    try:
        while True:
            h = await reader.readexactly(7)
            tid, _, ln, unit = struct.unpack(">HHHB", h)
            pdu = await reader.readexactly(ln - 1)
            fc = pdu[0]
            if fc in (3, 4):
                addr, qty = struct.unpack(">HH", pdu[1:5])
                if qty < 1 or qty > 125 or addr + qty > len(regs):
                    resp = bytes([fc | 0x80, 2])
                else:
                    with lock: vals = regs[addr:addr + qty]
                    resp = bytes([fc, qty * 2]) + b"".join(struct.pack(">H", v) for v in vals)
            elif fc == 6:
                addr, val = struct.unpack(">HH", pdu[1:5])
                if addr >= len(regs): resp = bytes([fc | 0x80, 2])
                else:
                    with lock: regs[addr] = val
                    resp = pdu[:5]
            else:
                resp = bytes([fc | 0x80, 1])
            writer.write(struct.pack(">HHHB", tid, 0, len(resp) + 1, unit) + resp)
            await writer.drain()
    except (asyncio.IncompleteReadError, ConnectionError):
        pass
    finally:
        writer.close()

CORS = {"Access-Control-Allow-Origin": "*", "Access-Control-Allow-Private-Network": "true", "Access-Control-Allow-Headers": "*"}

class Ctl(BaseHTTPRequestHandler):
    def do_GET(self):
        from urllib.parse import urlparse, parse_qs
        u = urlparse(self.path); q = parse_qs(u.query)
        if u.path == "/fault":
            n = (q.get("name") or [""])[0]
            if n == "clear": faults.clear()
            elif n in FAULTS: faults.add(n)
        if u.path == "/panel":                     # /panel?kill=1&override=0&start=1 (any subset), 0 or 1
            for k in panel:
                if k in q: panel[k] = (q[k][0] in ("1", "true", "on"))
        if u.path == "/wiring":                    # /wiring?set=key:gpio (empty gpio = unwire, repeat set=), /wiring?reset=1
            err = None
            if "reset" in q:
                with wlock:
                    for k, _, _, d in TERMINALS: WIRING[k] = d
                    wiring_save()
            for s in q.get("set", []):
                k, _, g = s.partition(":")
                try: err = wiring_set(k, int(g) if g.strip() != "" else None)
                except ValueError: err = "bad GPIO number"
                if err: break
            with wlock: body = json.dumps({"ok": err is None, "err": err, "wiring": dict(WIRING), "terminals": [{"key": k, "label": l, "dir": d, "default": df} for k, l, d, df in TERMINALS]}).encode()
            self.send_response(200); self.send_header("Content-Type", "application/json")
            for k, v in CORS.items(): self.send_header(k, v)
            self.end_headers(); self.wfile.write(body); return
        with lock: snap = {"regs": {"rpm": regs[R_RPM], "oil_x10": regs[R_OILP], "coolant_x10": regs[R_COOL], "throttle_x10": regs[R_THR]}, "model": dict(last)}
        body = json.dumps({"faults": sorted(faults), "panel": dict(panel), **snap}).encode()
        self.send_response(200); self.send_header("Content-Type", "application/json")
        for k, v in CORS.items(): self.send_header(k, v)
        self.end_headers(); self.wfile.write(body)
    def do_OPTIONS(self):
        self.send_response(204)
        for k, v in CORS.items(): self.send_header(k, v)
        self.end_headers()
    def log_message(self, *a): pass

async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--modbus-port", type=int, default=5020)
    ap.add_argument("--ctl-port", type=int, default=5021)
    ap.add_argument("--host-url", default="http://127.0.0.1:9092")
    ap.add_argument("--cold", action="store_true", help="real start sequence: engine begins stopped and cold, the ladder must crank, open the gas and switch the ignition on (pins 27, 28, 29)")
    a = ap.parse_args()
    wiring_load()
    threading.Thread(target=physics_loop, args=(a.host_url, 20, not a.cold, a.cold), daemon=True).start()
    threading.Thread(target=HTTPServer(("127.0.0.1", a.ctl_port), Ctl).serve_forever, daemon=True).start()
    srv = await asyncio.start_server(modbus_client, "127.0.0.1", a.modbus_port)
    print("engine sim: modbus tcp :%d, faults at http://127.0.0.1:%d/fault?name=%s|clear" % (a.modbus_port, a.ctl_port, "|".join(FAULTS)))
    async with srv: await srv.serve_forever()

if __name__ == "__main__":
    try: asyncio.run(main())
    except KeyboardInterrupt: pass
