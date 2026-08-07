@echo off
chcp 65001 >nul 2>&1
title reRViz2 — ROS 2 DDS Viewer

echo.
echo  ╔══════════════════════════════════════════════════╗
echo  ║   reRViz2 — ROS 2 DDS Viewer (Front+Back)      ║
echo  ║   Standalone Windows LAN Tool                   ║
echo  ╚══════════════════════════════════════════════════╝
echo.

:: Check Python
python --version >nul 2>&1
if %errorlevel% neq 0 (
    echo [ERROR] Python not found. Please install Python 3.10+
    pause
    exit /b 1
)

:: Check websockets
python -c "import websockets" >nul 2>&1
if %errorlevel% neq 0 (
    echo [Installing] websockets library...
    pip install websockets
)

:: Start backend
echo [Starting] Backend server...
cd /d "%~dp0backend"
python main.py %*

pause
