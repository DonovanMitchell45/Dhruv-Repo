@echo off
rem Double-click to start the AVR dashboard (backend\app.py) - the one with the Green / Blue funnel
rem droppers - and open it in your browser.
rem Keep this window open while you use it; close it (or Ctrl+C) to stop.

rem === DRONE ADDRESS - change this if the drone is not on its own hotspot ===
rem 192.168.4.1 = the drone's own Wi-Fi hotspot. If the drone is on the same
rem network as this PC instead, put the drone's IP address here.
set DRONE_IP=192.168.4.1

cd /d "%~dp0backend"

rem === WHICH PORT ===
rem Start at 1880. If something is already using it: when it is THIS dashboard, just open it;
rem when it is some other program (for example the other project's dashboard) leave that program
rem alone and use the next free port (1885, 1890, ...) so this dashboard still opens.
set UI_PORT=1880
set /a UI_LAST=UI_PORT+110
:check_port
netstat -ano | findstr /R /C:":%UI_PORT% .*LISTENING" >nul
if errorlevel 1 goto port_free
curl.exe -s -m 3 http://127.0.0.1:%UI_PORT%/ | findstr /C:"<title>AVR Dashboard</title>" >nul
if not errorlevel 1 goto already_running
echo Port %UI_PORT% is used by another program, not this dashboard:
powershell -NoProfile -Command "$p=(Get-NetTCPConnection -LocalPort %UI_PORT% -State Listen -ErrorAction SilentlyContinue | Select-Object -First 1).OwningProcess; if($p){(Get-CimInstance Win32_Process -Filter ('ProcessId='+$p)).CommandLine}" 2>nul
set /a UI_PORT=UI_PORT+5
if %UI_PORT% GTR %UI_LAST% goto no_free_port
echo Leaving it alone and trying port %UI_PORT% instead...
goto check_port

:port_free
set AVR_UI_PORT=%UI_PORT%

rem Set ROS2_WEBSOCKET_URL beforehand to override completely
rem (e.g. ws://127.0.0.1:9090 when running on the drone itself).
if not defined ROS2_WEBSOCKET_URL set ROS2_WEBSOCKET_URL=ws://%DRONE_IP%:9090
echo Looking for the drone at %ROS2_WEBSOCKET_URL%
echo This dashboard will be at http://127.0.0.1:%UI_PORT%/

rem Open the browser only once the backend is actually answering (it can take
rem 5-20 s to start); opening it earlier leaves a "can't be reached" page.
echo Starting... the dashboard opens in your browser as soon as it is ready.
start "" /b powershell -NoProfile -WindowStyle Hidden -Command "for($i=0;$i -lt 120;$i++){try{(New-Object Net.Sockets.TcpClient('127.0.0.1',%UI_PORT%)).Close();Start-Process 'http://127.0.0.1:%UI_PORT%/';exit}catch{Start-Sleep 1}}"

py app.py
echo.
echo Backend stopped.
pause
exit /b

:already_running
echo This dashboard is ALREADY running on port %UI_PORT%, so this window did not start a new one.
start "" http://127.0.0.1:%UI_PORT%/
pause
exit /b

:no_free_port
echo Could not find a free port between 1880 and %UI_LAST%. Close some programs and run this again.
pause
exit /b
