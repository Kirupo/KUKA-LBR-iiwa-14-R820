@echo off
rem Opens the iiwa torque control lab dashboard offline. Close this window to stop.
cd /d "%~dp0"
start "" http://localhost:8765/index.html
python -m http.server 8765
