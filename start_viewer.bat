@echo off
title ROS 2 Standalone DDS Viewer (Conda Env)
echo Activating Conda Environment...
if exist "C:\ProgramData\miniconda3\Scripts\activate.bat" (
    call "C:\ProgramData\miniconda3\Scripts\activate.bat" "C:\ProgramData\miniconda3"
)
echo Starting ROS 2 DDS Viewer on Windows...
"C:\ProgramData\miniconda3\python.exe" main_gui.py
if errorlevel 1 pause
