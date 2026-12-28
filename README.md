# Engine Twin

A digital twin for the Lance farm engine automation (Cummins NT 855 with an Altronic CD200).
It lets you write and test espLadder programs on a Mac or Windows PC with no ESP32 attached,
and later point a real ESP32 at the same engine sim.

```
espLadder editor  --HTTP-->  engine-twin host  --Modbus TCP-->  engine sim (Python)
 (looks like a board)     (real espLadder C scan engine,          (NT 855 + CD200 registers,
                           virtual pins)  <------ pins ---------   well water cooling, faults)
```

## Parts
- `host/` C++ program. Runs the same `ladder_vm` scan engine the ESP32 firmware uses and speaks the board's HTTP API, so espLadder sees it as a device (default `http://127.0.0.1:9092`).
- `sim/engine_sim.py` Python 3, standard library only. Modbus TCP server on port 5020 plus the engine physics.
- `lib/modbus.manifest.json` espLadder library with `MB_READ`, `MB_WRITE`, `MB_OK`. Add it in the Libraries tab.
- `demo/rpm_hold.ladder.json` demo program: holds RPM between 1150 and 1250 by pulsing the throttle actuator, and latches a shutdown on high coolant temp or low oil.
- `web/site.html` orbitable 3D model of the well site (three.js, runs in any browser). Opens in demo mode with a built-in engine, and switches to the real sim when `sim/engine_sim.py` is running and the page is opened locally (`cd web && python3 -m http.server 8000`, then http://localhost:8000/site.html). Camera presets: `site.html#west`, `#north`, `#gear`, `#top`, `#iso`.
- `vendor/` `ladder_vm.cpp/.h` copied from espLadder (MIT) and `httplib.h` (cpp-httplib, MIT).

## Run
Build once (CMake and a C++17 compiler):
```
cmake -S . -B build
cmake --build build
```
Then in two terminals:
```
python3 sim/engine_sim.py          # Windows: python sim\engine_sim.py
./build/engine-twin                # Windows: build\Debug\engine-twin.exe
```
In espLadder set the device address to `127.0.0.1:9092`, open `demo/rpm_hold.ladder.json`, download and run.

## Engine model
- Registers (CD200 style, 40009 is offset 8): RPM 40009, oil pressure x10 40010, coolant F x10 40011, supply volts x10 40012, running 40013, throttle position x10 40014.
- Throttle actuator: ladder output pin 25 opens, pin 26 closes (about 8 percent of stroke per second). Idle is about 700 RPM at zero throttle, rated 1800.
- Sim drives ladder inputs: pin 32 engine running, pin 33 high coolant temp (over 210 F), pin 34 low oil.
- No fan. Coolant is cooled by a heat exchanger in the well water pipe, so heat rejection follows well water flow, not RPM.
- Starting: ladder outputs pin 27 starter, 28 gas valve, 29 ignition power. Run the sim with `--cold` to start from a stopped, cold engine; without it the engine is already running (old behavior). Extra registers: 40015 battery amps x10 (two's complement), 40016 state bits (1 starter, 2 ignition firing, 4 gas open, 8 running), 40017 vacuum inHg x10, 40018 fault bits.
- Physics: `sim/engine_model.py` is a crank-angle model (6 cylinder gas engine, 12 V starter with solenoid, battery sag, governor with droop, oil and coolant). `web/engine_model.js` is the identical JavaScript port; `python3 scripts/model_parity.py` checks they match.
- Faults: `http://127.0.0.1:5021/fault?name=lowoil|overheat|nowater|foulhx|weakbattery|nostart|overspeed|nofuel|misfire|stall|clear`
- Engine page (`web/engine.html`): keys R start, T stop, hold S crank, I ignition, G gas, [ ] throttle (1 %, shift 10 %), X x-ray (flywheel and water), D hide text, 1 to 0 faults, C clear. Add `?link=http://127.0.0.1:5021` to follow the real sim.

## 3D site model
Built from the owner's photos and video. Engine faces north on a steel stand about 0.9 m high, Altronic CD200 and four gauges on the west face, tan heat exchanger tower with cap and pump housing at the north end, stainless air cleaner, 4 ft driveline south to a right angle gearbox on the well head, rusty flanged discharge pipe elbowing under the driveline and running north under the stand. Moving parts: driveline, gearbox cap, gauge needles, throttle actuator rod, water flow, exhaust. Placeholders: gauge labels, actuator, and all dimensions except those the owner gave. Replace dimensions with tape measures or a 3D scan when available.

## Status (first pass)
- Tested on Linux only: the loop (ladder reads RPM over Modbus, opens and closes the throttle, settles in band) and loss of well water are verified.
- The Windows and macOS code paths (sockets, CMake) are written but not yet built on those systems.
- The `modbus` library's ESP32 side is a placeholder (`expr: 0`). A real Modbus RTU over RS-485 version for the board still has to be written.
- Not in the twin: trends, MQTT, OTA, Wi-Fi setup (the host answers these with a clear "not supported").
- Physics numbers are plausible guesses. Tune them against real engine logs from the pi-farm.

## Panel controls (kill knob, override toggle, start pushbutton)
The real engine panel has only three controls, modeled in `engine_model` and the engine page:
- **Kill knob** grounds the G lead of the CD200 (no spark). Always wins.
- **Murphy gauges** also ground the G lead: low oil (below 10 psi) and high water temp (above 210 F). Estimates, set in `CFG` (`trip_oil_psi`, `trip_water_f`).
- **Override toggle** bypasses the Murphy switches only (needed to crank, oil pressure is low until it runs).
- **Start pushbutton** energizes the starter solenoid, in parallel with the ladder's starter output (pin 27).

Sim: `GET http://127.0.0.1:5021/panel?kill=1&override=0&start=1` (any subset, 0 or 1; also returned as `panel` by `/fault`). Ladder input pins: 35 G lead grounded, 36 start pushbutton, 37 kill knob pulled, 38 override on. State register bits 16 (G lead), 32 (kill), 64 (override), 128 (start pushbutton). Page keys: K kill, O override, S hold for the pushbutton (or click the 3D switches).

Sound retune (Dec 27): the running engine tone is built from crank-order partials measured from a real engine video (firing tone dominant, weak highs). Starting sounds are unchanged until a real start recording is available.
