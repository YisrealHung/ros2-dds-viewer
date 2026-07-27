@echo off
title Configure Windows Firewall for ROS 2 DDS Traffic
echo ============================================================
echo   Setting Up Windows Firewall Rules for ROS 2 DDS (UDP 7400-7500)
echo ============================================================
echo.

:: Check for Administrator privileges
net session >nul 2>&1
if %errorlevel% neq 0 (
    echo [ERROR] This script requires Administrator privileges!
    echo Right-click 'setup_firewall.bat' and select 'Run as administrator'.
    echo.
    pause
    exit /b 1
)

echo Adding Windows Defender Firewall Inbound Rule for ROS 2 DDS UDP ports (7400-7500)...
netsh advfirewall firewall add rule name="ROS2 DDS UDP Multicast Inbound" dir=in action=allow protocol=UDP localport=7400-7500 >nul 2>&1
netsh advfirewall firewall add rule name="ROS2 DDS UDP Multicast Outbound" dir=out action=allow protocol=UDP localport=7400-7500 >nul 2>&1

if %errorlevel% equ 0 (
    echo.
    echo [SUCCESS] Windows Firewall rules added successfully!
    echo ROS 2 DDS UDP Multicast and Unicast traffic is now allowed on LAN.
) else (
    echo [WARNING] Could not add firewall rules. Please verify Administrator privileges.
)

echo.
pause
