@echo off
cd /d "%~dp0"
title STM32 SmartGimbal Radar

echo.
echo   ===================================
echo     STM32 SmartGimbal Radar v3
echo   ===================================
echo.
echo   Checking Python...

where python >nul 2>&1
if %errorlevel% neq 0 (
    echo   [ERROR] Python not found. Install Python 3 first.
    echo.
    pause
    exit /b 1
)

echo   Starting radar viewer...
echo   Select COM port and click [Connect]
echo.

python radar_viewer.py

if %errorlevel% neq 0 (
    echo.
    echo   Program exited with code: %errorlevel%
)
pause
