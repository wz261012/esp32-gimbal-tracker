@echo off
chcp 65001 >nul
cd /d "%~dp0"
title Gimbal Tracker
if "%PYTHON%"=="" set "PYTHON=python"

for /f "tokens=5" %%p in ('netstat -ano ^| findstr ":8080" ^| findstr "LISTENING"') do taskkill /f /pid %%p >nul 2>&1
timeout /t 1 >nul
start "" "http://127.0.0.1:8080"

:run
"%PYTHON%" -u gimbal_web.py --port 8080 >> "web.log" 2>&1
echo [exit] %ERRORLEVEL% - restarting in 5s (close this window to stop)
timeout /t 5 >nul
goto run
