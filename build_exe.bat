@echo off
title Build Portable Windows EXE - ROS 2 DDS Viewer

echo ============================================================
echo   ROS 2 DDS Viewer - One-Click Portable EXE Build Script
echo ============================================================
echo.

if exist "C:\ProgramData\miniconda3\Scripts\activate.bat" (
    call "C:\ProgramData\miniconda3\Scripts\activate.bat" "C:\ProgramData\miniconda3"
)

set CONDA_PY=C:\ProgramData\miniconda3\python.exe

echo 1. Target Python: %CONDA_PY%
"%CONDA_PY%" --version

echo.
echo 2. Ensuring required packages (PyQt6, cyclonedds, numpy, pyinstaller)...
"%CONDA_PY%" -m pip install PyQt6 cyclonedds numpy pyinstaller

echo.
echo 3. Building Standalone Windows Portable Application...
"%CONDA_PY%" -m PyInstaller --noconfirm --onedir --windowed --name ROS2_DDS_Viewer --collect-all PyQt6 --collect-all cyclonedds --add-data dds_config.xml;. main_gui.py

if errorlevel 1 (
    echo.
    echo [ERROR] Build failed! Please check the output above.
    pause
    exit /b 1
)

echo.
echo 4. Copying deployment files (dds_config.xml, setup_firewall.bat)...
copy /Y dds_config.xml dist\ROS2_DDS_Viewer\ >nul
copy /Y setup_firewall.bat dist\ROS2_DDS_Viewer\ >nul

echo.
echo ============================================================
echo   EXE BUILD SUCCESSFUL!
echo   Distribution Folder: dist\ROS2_DDS_Viewer
echo   Main Executable:     dist\ROS2_DDS_Viewer\ROS2_DDS_Viewer.exe
echo ============================================================
echo.
echo You can zip and distribute the entire 'dist\ROS2_DDS_Viewer' folder
echo to any blank Windows PC without Python or ROS 2 installed!
echo.
pause
