@echo off
title ESP32 AGV Dashboard

cd /d "%~dp0server"

if not exist node_modules (
    echo Installing locked dependencies...
    call npm ci
    if errorlevel 1 exit /b 1
)

echo.
echo Starting the AGV dashboard...
call npm start

pause
