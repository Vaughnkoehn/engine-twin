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
- Faults: `http://127.0.0.1:5021/fault?name=nowater|foulhx|lowoil|stall|clear`

## Status (first pass)
- Tested on Linux only: the loop (ladder reads RPM over Modbus, opens and closes the throttle, settles in band) and loss of well water are verified.
- The Windows and macOS code paths (sockets, CMake) are written but not yet built on those systems.
- The `modbus` library's ESP32 side is a placeholder (`expr: 0`). A real Modbus RTU over RS-485 version for the board still has to be written.
- Not in the twin: trends, MQTT, OTA, Wi-Fi setup (the host answers these with a clear "not supported").
- Physics numbers are plausible guesses. Tune them against real engine logs from the pi-farm.
