@echo off
title ROS 2 Standalone DDS Viewer (Conda Env: env)
echo Activating Conda Environment (env)...

:: Activate local conda environment 'env'
call conda activate env 2>nul
if errorlevel 1 (
    if exist "%USERPROFILE%\miniconda3\Scripts\activate.bat" (
        call "%USERPROFILE%\miniconda3\Scripts\activate.bat" "%USERPROFILE%\miniconda3"
        call conda activate env
    ) else if exist "C:\ProgramData\miniconda3\Scripts\activate.bat" (
        call "C:\ProgramData\miniconda3\Scripts\activate.bat" "C:\ProgramData\miniconda3"
        call conda activate env
    )
)

echo Checking and configuring Windows Firewall for ROS 2 DDS ports (7400-7600 UDP)...
netsh advfirewall firewall add rule name="ROS2_DDS_UDP_In" dir=in action=allow protocol=UDP localport=7400-7600 >nul 2>&1
netsh advfirewall firewall add rule name="ROS2_DDS_UDP_Out" dir=out action=allow protocol=UDP localport=7400-7600 >nul 2>&1

echo Starting ROS 2 DDS Viewer on Windows...
python main_gui.py
if errorlevel 1 pause


