#!/usr/bin/env python3
"""Run the same scripted scenario through sim/engine_model.py and web/engine_model.js and compare the traces.
Usage: python3 scripts/model_parity.py   (needs node)"""
import json, os, subprocess, sys
root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(root, "sim"))
from engine_model import EngineModel

# (seconds, inputs): cold crank with a short fuel-lag, run at idle, raise throttle, apply faults, stop
SCRIPT = [
    (0.3, dict(ign=True, fuel=True)),
    (3.5, dict(starter=True, ign=True, fuel=True, override=True)),
    (4.0, dict(ign=True, fuel=True, override=True)),
    (0.0, dict(thr_set=100.0)),
    (8.0, dict(ign=True, fuel=True)),
    (3.0, dict(ign=True, fuel=True, faults=["lowoil", "misfire"])),
    (2.0, dict(ign=True, fuel=True, kill=True)),
    (3.0, dict(ign=True, fuel=True, override=True, pstart=True)),
    (3.0, dict()),
]
DT = 0.02

def run_py():
    m = EngineModel(cold=True); out = []
    for dur, inp in SCRIPT:
        if "thr_set" in inp: m.thr = inp["thr_set"]; continue
        i = dict(inp); i["faults"] = set(inp.get("faults", []))
        for _ in range(int(round(dur / DT))):
            m.step(DT, i); s = m.snapshot(); out.append([s["rpm"], s["v_batt"], s["i_batt"], s["oil_psi"], s["cool_f"], s["map_kpa"], s["fires"]])
    return out

JS = r"""
const {EngineModel}=require(process.argv[1]); const SCRIPT=JSON.parse(process.argv[2]); const DT=%s;
const m=new EngineModel({cold:true}); const out=[];
for(const [dur,inp] of SCRIPT){ if('thr_set' in inp){m.thr=inp.thr_set;continue;}
  const i=Object.assign({},inp); i.faults=new Set(inp.faults||[]);
  for(let k=0;k<Math.round(dur/DT);k++){ m.step(DT,i); const s=m.snapshot(); out.push([s.rpm,s.v_batt,s.i_batt,s.oil_psi,s.cool_f,s.map_kpa,s.fires]); } }
console.log(JSON.stringify(out));
""" % DT

def main():
    py = run_py()
    r = subprocess.run(["node", "-e", JS, os.path.join(root, "web", "engine_model.js"), json.dumps(SCRIPT)], capture_output=True, text=True)
    if r.returncode: print(r.stderr); sys.exit(1)
    js = json.loads(r.stdout)
    names = ["rpm", "volts", "amps", "oil", "coolant", "map", "fires"]
    worst = [0.0] * 7; at = [0] * 7
    for k, (a, b) in enumerate(zip(py, js)):
        for j in range(7):
            d = abs(a[j] - b[j])
            if d > worst[j]: worst[j] = d; at[j] = k
    print("steps compared:", min(len(py), len(js)), "(python %d, js %d)" % (len(py), len(js)))
    for j in range(7): print("  %-8s worst abs difference %.6g at t=%.2f s" % (names[j], worst[j], at[j] * DT))
    ok = worst[0] < 1.0 and worst[6] <= 1
    print("PARITY OK" if ok else "PARITY FAILED"); sys.exit(0 if ok else 2)
main()
