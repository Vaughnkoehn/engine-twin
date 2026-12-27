@echo off
rem Engine Twin dev server: serves web\ on http://localhost:8000 and opens the engine page.
rem Real sim (optional): python sim\engine_sim.py --cold in another window, then open engine.html?link=http://127.0.0.1:5021
cd /d "%~dp0web"
start "" http://localhost:8000/engine.html
python -m http.server 8000
