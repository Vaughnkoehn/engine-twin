# Engine Twin (context for Claude)
Digital twin for the Lance NT 855 / CD200 irrigation engines, so espLadder programs can be tested on a PC.
- `host/main.cpp`: fakes the espLadder board HTTP API around the real C scan engine (vendor/ladder_vm). Virtual pins at /twin/pins and /twin/pin.
- `host/modbus_client.h`: Modbus TCP client on a background thread (cache based, so scans never block). Addresses 40001+ are accepted.
- `sim/engine_sim.py`: Modbus server and engine physics. Pin numbers and register map are constants at the top.
- `lib/modbus.manifest.json` and `scripts/make_demo.mjs` (needs an espLadder checkout) produce `demo/rpm_hold.ladder.json`.
- Engine layout facts: engine faces north, driveline out the south to the gearbox, no fan, small square-tube heat exchanger north of and above the engine, cooled inside the well water pipe.
- Keep README.md and this file current. Ask before changing behavior the user did not request.
- Pending: real ESP32 Modbus RTU library, Windows and macOS build checks, GitHub repo (name: engine-twin).
