@echo off
REM Starts the DEXI stand-in simulator and the dashboard in two windows, then opens both pages.
REM SITL only: live flight commands go to the local simulator, never to a real drone.
REM Close the two windows (or press Ctrl+C in them) to stop.
cd /d "%~dp0"
set PY=py -3.12
where py >nul 2>nul || set PY=python
start "DEXI simulator (rosbridge 9090, QGC 9091)" cmd /k %PY% sim\dexi_sim.py
timeout /t 3 /nobreak >nul
start "DEXI dashboard (1881)" cmd /k "set ROS2_WEBSOCKET_URL=ws://127.0.0.1:9090&& set DEXI_ENABLE_LIVE_MISSION=1&& set DEXI_NO_BROWSER=1&& %PY% backend\main.py"
timeout /t 4 /nobreak >nul
start "" http://127.0.0.1:9091/
start "" http://127.0.0.1:1881/
