@echo off
chcp 65001 >nul
title Build Portable Windows EXE - ROS 2 DDS Viewer

echo ============================================================
echo   🚀 ROS 2 DDS Viewer - One-Click Portable EXE Build Script
echo ============================================================
echo.

echo 1. Activating Conda Environment (ros2_dds)...
call conda activate ros2_dds
if errorlevel 1 (
    echo [ERROR] Failed to activate conda environment 'ros2_dds'!
    pause
    exit /b 1
)

echo.
echo 2. Checking PyInstaller installation...
python -m pyinstaller --version >nul 2>&1
if errorlevel 1 (
    echo [INFO] Installing PyInstaller...
    pip install pyinstaller
)

echo.
echo 3. Building Standalone Windows Portable Application...
python -m pyinstaller --noconfirm --onedir --windowed ^
    --name "ROS2_DDS_Viewer" ^
    --collect-all cyclonedds ^
    --collect-all PyQt6 ^
    --add-data "dds_config.xml;." ^
    main_gui.py

if errorlevel 1 (
    echo.
    echo [ERROR] Build failed! Please check the output above.
    pause
    exit /b 1
)

echo.
echo 4. Copying deployment files (dds_config.xml, setup_firewall.bat)...
copy /Y "dds_config.xml" "dist\ROS2_DDS_Viewer\" >nul
copy /Y "setup_firewall.bat" "dist\ROS2_DDS_Viewer\" >nul

echo.
echo ============================================================
echo   🎉 EXE BUILD SUCCESSFUL!
echo   📁 Distribution Folder: dist\ROS2_DDS_Viewer
echo   📄 Main Executable:     dist\ROS2_DDS_Viewer\ROS2_DDS_Viewer.exe
echo ============================================================
echo.
echo You can zip and distribute the entire 'dist\ROS2_DDS_Viewer' folder
echo to any blank Windows PC without Python or ROS 2 installed!
echo.
pause
