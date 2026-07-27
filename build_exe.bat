@echo off
title Build Portable Windows EXE - ROS 2 DDS Viewer

echo ============================================================
echo   ROS 2 DDS Viewer - One-Click Portable EXE Build Script
echo ============================================================
echo.

set CONDA_PY=D:\condaenv\cuda\python.exe

echo 1. Target Python: %CONDA_PY%
"%CONDA_PY%" --version

echo.
echo 2. Checking PyInstaller module in D:\condaenv\cuda...
"%CONDA_PY%" -m PyInstaller --version >nul 2>&1
if errorlevel 1 (
    echo [INFO] Installing PyInstaller into D:\condaenv\cuda...
    "%CONDA_PY%" -m pip install pyinstaller
)

echo.
echo 3. Building Standalone Windows Portable Application...
"%CONDA_PY%" -m PyInstaller --noconfirm --onedir --windowed --name ROS2_DDS_Viewer --hidden-import PyQt6 --hidden-import PyQt6.QtCore --hidden-import PyQt6.QtGui --hidden-import PyQt6.QtWidgets --collect-all PyQt6 --collect-all cyclonedds --add-data dds_config.xml;. main_gui.py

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
