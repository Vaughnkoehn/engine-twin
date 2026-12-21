# Engine Twin (context for Claude)
Digital twin for the Lance NT 855 / CD200 irrigation engines, so espLadder programs can be tested on a PC.
- `host/main.cpp`: fakes the espLadder board HTTP API around the real C scan engine (vendor/ladder_vm). Virtual pins at /twin/pins and /twin/pin.
- `host/modbus_client.h`: Modbus TCP client on a background thread (cache based, so scans never block). Addresses 40001+ are accepted.
- `sim/engine_sim.py`: Modbus server and engine physics. Pin numbers and register map are constants at the top.
- `lib/modbus.manifest.json` and `scripts/make_demo.mjs` (needs an espLadder checkout) produce `demo/rpm_hold.ladder.json`.
- `web/site.html`: single file three.js 3D well site. Same physics shape as the sim in demo mode, polls http://127.0.0.1:5021/fault in linked mode (sim has CORS on that port). Artifact copy cannot reach localhost (CSP), so linked mode needs the local copy.
- Engine layout facts: engine faces north, driveline out the south to the gearbox, no fan, small square-tube heat exchanger north of and above the engine, cooled inside the well water pipe. From photos: discharge pipe runs north under the stand and out past the tower (not east), gauge labels unverified. Owner corrections: white tank "2" is south of the gearhead; gearhead has a toothed collar between the lower body and the upper drum; black oil dripper barrel on its own stand east of the gearhead with a rusty hose to a T fitting and needle valve low on the east side; black drum at the north end is unidentified.
- Keep README.md and this file current. Ask before changing behavior the user did not request.
- Pending: real ESP32 Modbus RTU library, Windows and macOS build checks, GitHub repo (name: engine-twin).

- Oil dripper drum: confirmed by owner as a 55 gal drum lying on its side (modeled on a cradle behind the gearhead, hose to T fitting and needle valve).
- Manifold: one continuous rail on the west face with 6 evenly spaced runners (z spacing 0.22 centered on the head), gas inlet hose from the carburetor at the rail center. Air cleaner and carburetor centered on the engine (z -0.2). Owner described it; which side the real manifold is on is unverified.
- Oil drum bungs are on the south end (toward the white tank); the oil dripper line tees into the low bung (owner confirmed). Oiler camera preset now looks from the southeast.
