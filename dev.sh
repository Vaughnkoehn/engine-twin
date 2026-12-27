#!/bin/sh
# Engine Twin dev server: serves web/ on http://localhost:8000 and opens the engine page.
# Add the real sim with:  python3 sim/engine_sim.py --cold   (another terminal), then open engine.html?link=http://127.0.0.1:5021
cd "$(dirname "$0")/web" || exit 1
URL=http://localhost:8000/engine.html
( sleep 1; (command -v open >/dev/null && open "$URL") || (command -v xdg-open >/dev/null && xdg-open "$URL") ) &
exec python3 -m http.server 8000
