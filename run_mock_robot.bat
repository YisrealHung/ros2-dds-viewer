@echo off
title ROS 2 Mock DDS Publisher (Conda Env)
echo Activating Conda Environment...
if exist "C:\ProgramData\miniconda3\Scripts\activate.bat" (
    call "C:\ProgramData\miniconda3\Scripts\activate.bat" "C:\ProgramData\miniconda3"
)
echo Starting simulated ROS 2 DDS LaserScan publisher (/scan) on LAN...
"C:\ProgramData\miniconda3\python.exe" mock_publisher.py
if errorlevel 1 pause
