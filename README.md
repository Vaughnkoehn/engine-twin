# Engine Twin

A digital twin for the Lance farm engine automation (Cummins NT 855 with an Altronic CD200).
It lets you write and test espLadder programs on a Mac or Windows PC with no ESP32 attached,
and later point a real ESP32 at the same engine sim.

```
espLadder editor  --HTTP-->  engine-twin host  --Modbus TCP-->  engine sim (Python)
 (looks like a board)     (real espLadder C scan engine,          (NT 855 + CD200 registers,
                           virtual pins)  <------ pins ---------   well water cooling, faults)
```

## Getting started (read this first)

Pick the path you need. You can do Path 1 in five minutes and come back to Path 2 later.

### Path 1: just look at the 3D engine (no building)
You need **Git** and **Python 3** and an internet connection (three.js loads from a CDN).

1. Install Git (https://git-scm.com/downloads) and Python 3 (https://www.python.org/downloads/). On Windows, tick **Add python.exe to PATH** in the Python installer.
2. Open a terminal (Mac: Terminal, Windows: PowerShell) and run:
```
git clone https://github.com/Vaughnkoehn/engine-twin.git
cd engine-twin
./dev.sh          # Windows: dev.bat
```
3. The browser opens `http://localhost:8000/engine.html`. Press **R** to start the engine, **T** to stop. Click the page first so it gets the keyboard, and sound starts on the first key press.

If the script does not open a browser, start it by hand: `cd web`, `python3 -m http.server 8000` (Windows: `python -m http.server 8000`), then open the address above. On Mac/Linux, if `./dev.sh` says permission denied, run `chmod +x dev.sh` once.

### Path 2: the full twin (espLadder editor, host program and engine sim)
Extra tools needed once: a **C++17 compiler** and **CMake**.

| System | Install |
|---|---|
| Mac | `xcode-select --install`, then `brew install cmake python` (Homebrew from https://brew.sh) |
| Windows | Visual Studio Build Tools with the **Desktop development with C++** workload (includes CMake), or `winget install Kitware.CMake` plus the Build Tools. Use the **x64 Native Tools Command Prompt** or PowerShell after installing |
| Linux (Debian/Ubuntu) | `sudo apt install build-essential cmake python3 git` |

1. Clone the repo (see Path 1, step 2) and `cd engine-twin`.
2. Build the host once:
```
cmake -S . -B build
cmake --build build
```
   Windows: use `cmake --build build --config Debug`. The program is then `build\Debug\engine-twin.exe`.
3. Open **two terminals** in the `engine-twin` folder.
   - Terminal 1 (engine sim): `python3 sim/engine_sim.py` (Windows: `python sim\engine_sim.py`). Add `--cold` to start with a stopped, cold engine.
   - Terminal 2 (host): `./build/engine-twin` (Windows: `build\Debug\engine-twin.exe`).
4. Check that both are alive: open `http://127.0.0.1:5021/fault` in a browser. You should see JSON with `rpm`. The host answers on `http://127.0.0.1:9092`.
5. In the espLadder editor, set the device address to `127.0.0.1:9092`, add `lib/modbus.manifest.json` in the Libraries tab, open `demo/rpm_hold.ladder.json`, then download and run.
6. Optional 3D view of the running sim: with the sim running, serve `web/` as in Path 1 and open `http://localhost:8000/engine.html?link=http://127.0.0.1:5021`.

Ports used: 9092 (host, espLadder), 5020 (Modbus TCP), 5021 (sim HTTP and faults), 8000 (3D page). If one is busy, close the other program that uses it.

### Troubleshooting
- `python3: command not found` on Windows: use `python` instead, or reinstall Python with Add to PATH ticked.
- `cmake: command not found`: reopen the terminal after installing, or run from the Visual Studio Native Tools prompt on Windows.
- The 3D page is blank: you need internet for the three.js CDN, and the page must be opened through `http://localhost:8000`, not by double clicking the file.
- No sound: click the page and press any key first (browsers block audio until then). **M** mutes.
- The Windows and macOS builds have not been tested yet. If a build fails, copy the first error line into an issue or send it over.
- `demo/rpm_hold.ladder.json` is already built. `scripts/make_demo.mjs` (needs Node and an espLadder checkout) is only for regenerating it.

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

## ESP32 Pins tab (wiring map)
The engine page (`web/engine.html`) has two tabs at the top: **3D Engine** and **ESP32 Pins**. The Pins tab shows the ESP32 DevKit V1 (30 pin) and the 12 signals of the engine sim: five that the ladder drives (throttle open, throttle close, starter relay, gas valve, ignition power) and seven the sim drives into the ladder (engine running, high coolant temp, low oil, G lead grounded, start pushbutton, kill knob, override). Pick the pin for each signal in the list, or click a row and then a pin on the board. The tab refuses an output on an input-only pin (34, 35, 36, 39), a pin used twice, and pins that are not on the board (the old defaults 28, 29, 37 and 38 show red until you move them). Boot strap pins (2, 5, 12, 15) are marked.
- Linked mode (`engine.html?link=http://127.0.0.1:5021`): the sim keeps the map (`GET /wiring`, `/wiring?set=key:gpio`, `/wiring?reset=1`, saved in `sim/wiring.json`) and really moves the signal to that GPIO number on the host, so the ladder tags must use the same pin. Lights show live pin states from the twin host (`http://127.0.0.1:9092/twin/pins`, change with `?host=`).
- Demo mode (no link): the map is only saved in the browser.

### 4-20 mA analog inputs
Oil pressure, water temperature and manifold vacuum are 4-20 mA transmitters read through a 150 ohm shunt (0.6 to 3.0 V) on ESP32 ADC1 pins (32 to 36, 39). In the twin the sim writes the ADC counts (0 to 4095 at the 3.1 V range) to the host, and the host answers espLadder's built-in `ain` library (AIN_RAW, AIN_MV, AIN_SCALE). Defaults: oil GPIO 36, water 39, vacuum 35. Assumed transmitter ranges (change `ANALOG` in `sim/engine_sim.py` and `AN` in `web/engine.html` if yours differ): oil 0 to 100 psi, water 0 to 250 F, vacuum 0 to 30 inHg. Example ladder: `node scripts/make_demo_analog.mjs /path/to/espLadder` writes `demo/analog_alarms.ladder.json` (closes the throttle on low oil or high water temp).

## Engine model
- Registers (CD200 style, 40009 is offset 8): RPM 40009, oil pressure x10 40010, coolant F x10 40011, supply volts x10 40012, running 40013, throttle position x10 40014.
- Throttle actuator: ladder output pin 25 opens, pin 26 closes (about 8 percent of stroke per second). Idle is about 700 RPM at zero throttle, rated 1800.
- Sim drives ladder inputs: pin 32 engine running, pin 33 high coolant temp (over 210 F), pin 34 low oil.
- No fan. Coolant is cooled by a heat exchanger in the well water pipe, so heat rejection follows well water flow, not RPM.
- Starting: ladder outputs pin 27 starter, 28 gas valve, 29 ignition power. Run the sim with `--cold` to start from a stopped, cold engine; without it the engine is already running (old behavior). Extra registers: 40015 battery amps x10 (two's complement), 40016 state bits (1 starter, 2 ignition firing, 4 gas open, 8 running), 40017 vacuum inHg x10, 40018 fault bits.
- Physics: `sim/engine_model.py` is a crank-angle model (6 cylinder gas engine, 12 V starter with solenoid, battery sag, governor with droop, oil and coolant). `web/engine_model.js` is the identical JavaScript port; `python3 scripts/model_parity.py` checks they match.
- Faults: `http://127.0.0.1:5021/fault?name=lowoil|overheat|nowater|foulhx|weakbattery|nostart|overspeed|nofuel|misfire|stall|clear`
- Engine page (`web/engine.html`): keys R auto start, T stop, hold S pushbutton, K kill, O override, G gas (or click the gas valve), [ ] throttle (1 %, shift 10 %, or click and drag the throttle handle), X x-ray (flywheel and water), D info panel, M mute, 1 to 0 faults, C clear. Ignition is always powered, the ECM enables spark after it syncs on the flywheel. Add `?link=http://127.0.0.1:5021` to follow the real sim.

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
