#!/usr/bin/env python3
"""Engine Twin sim: a Cummins NT 855 + Altronic CD200 stand-in. Standard library only.

- Modbus TCP server (default port 5020, unit id ignored) exposing the CD200 registers.
- Physics: throttle actuator -> RPM (first order lag) -> oil pressure, coolant temp.
- Bridge to the Engine Twin host over HTTP: reads the ladder's output pins (throttle open/close),
  drives input pins (engine running, alarms).
- Fault control: http://127.0.0.1:5021/fault?name=nowater|foulhx|lowoil|stall|clear
"""
import argparse, asyncio, json, struct, threading, time, urllib.request
from http.server import BaseHTTPRequestHandler, HTTPServer

# Register map (zero based offsets; 40009 in CD200 docs is offset 8)
WELL_F = 60.0
R_RPM, R_OILP, R_COOL, R_VOLTS, R_RUN, R_THR = 8, 9, 10, 11, 12, 13
# Virtual pins on the twin host (change here and in the ladder together)
PIN_OPEN, PIN_CLOSE = 25, 26          # outputs from the ladder: throttle actuator open / close
PIN_RUNNING, PIN_HITEMP, PIN_LOWOIL = 32, 33, 34   # inputs to the ladder

regs = [0] * 128
lock = threading.Lock()
faults = set()

class Engine:
    def __init__(self):
        self.thr = 0.0       # actuator position 0..100 %
        self.rpm = 0.0
        self.cool = 140.0    # F, warm start
        self.run = True
        self.stroke_pct_per_s = 8.0
    def step(self, dt, opening, closing):
        if opening and not closing: self.thr = min(100.0, self.thr + self.stroke_pct_per_s * dt)
        if closing and not opening: self.thr = max(0.0, self.thr - self.stroke_pct_per_s * dt)
        idle, rated = 700.0, 1800.0
        target = idle + (rated - idle) * (self.thr / 100.0) if self.run else 0.0
        if "stall" in faults: target = 0.0
        tau = 1.5 if target > self.rpm else 2.5   # spools up slower than it falls
        self.rpm += (target - self.rpm) * min(1.0, dt / tau)
        if target == 0.0 and self.rpm < 50: self.rpm = 0.0
        load = self.rpm / rated
        # No fan: coolant is cooled by a heat exchanger in the well water pipe (water ~60 F).
        # Heat in follows load; heat out follows (coolant - well water) times water flow.
        flow = 0.0 if "nowater" in faults else (0.35 if "foulhx" in faults else 1.0)
        heat_in = 0.63 * load + (0.2 if self.rpm > 0 else 0.0)   # F per second (large thermal mass)
        heat_out = 0.0067 * flow * (self.cool - WELL_F)
        self.cool += (heat_in - heat_out) * dt
        oil = 0.0 if self.rpm == 0 else 20.0 + 35.0 * min(1.0, self.rpm / 1500.0)
        if "lowoil" in faults: oil *= 0.3
        self.oil = oil

def publish(e):
    with lock:
        regs[R_RPM] = int(e.rpm)
        regs[R_OILP] = int(e.oil * 10)
        regs[R_COOL] = int(e.cool * 10)
        regs[R_VOLTS] = 138 if e.rpm > 500 else 124
        regs[R_RUN] = 1 if e.rpm > 400 else 0
        regs[R_THR] = int(e.thr * 10)

def http(url, data=None):
    req = urllib.request.Request(url, data=data.encode() if data else None)
    with urllib.request.urlopen(req, timeout=1) as r:
        return r.read().decode()

def physics_loop(host_url, hz=20):
    e = Engine(); dt = 1.0 / hz; link_ok = None
    while True:
        t0 = time.time()
        opening = closing = False
        try:
            pins = json.loads(http(host_url + "/twin/pins"))
            opening = pins["out"].get(str(PIN_OPEN), 0) == 1
            closing = pins["out"].get(str(PIN_CLOSE), 0) == 1
            e.step(dt, opening, closing); publish(e)
            http(host_url + "/twin/pin", "%d %d\n%d %d\n%d %d\n" % (
                PIN_RUNNING, 1 if e.rpm > 400 else 0,
                PIN_HITEMP, 1 if e.cool > 210 else 0,
                PIN_LOWOIL, 1 if (e.rpm > 400 and e.oil < 15) else 0))
            if link_ok is not True: print("host link up"); link_ok = True
        except Exception:
            if link_ok is not False: print("waiting for twin host at", host_url); link_ok = False
            e.step(dt, False, False); publish(e)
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
            elif n in ("overheat", "lowoil", "stall", "nowater", "foulhx"): faults.add(n)
        with lock: snap = {"regs": {"rpm": regs[R_RPM], "oil_x10": regs[R_OILP], "coolant_x10": regs[R_COOL], "throttle_x10": regs[R_THR]}}
        body = json.dumps({"faults": sorted(faults), **snap}).encode()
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
    a = ap.parse_args()
    threading.Thread(target=physics_loop, args=(a.host_url,), daemon=True).start()
    threading.Thread(target=HTTPServer(("127.0.0.1", a.ctl_port), Ctl).serve_forever, daemon=True).start()
    srv = await asyncio.start_server(modbus_client, "127.0.0.1", a.modbus_port)
    print("engine sim: modbus tcp :%d, faults at http://127.0.0.1:%d/fault?name=nowater|foulhx|lowoil|stall|clear" % (a.modbus_port, a.ctl_port))
    async with srv: await srv.serve_forever()

if __name__ == "__main__":
    try: asyncio.run(main())
    except KeyboardInterrupt: pass
