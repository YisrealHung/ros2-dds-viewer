@echo off
title Build Portable Windows EXE - ROS 2 DDS Viewer

echo ============================================================
echo   ROS 2 DDS Viewer - One-Click Portable EXE Build Script
echo ============================================================
echo.

:: Activate local conda environment 'env'
echo Activating Conda Environment (env)...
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

:: Detect Python binary automatically
set "CONDA_PY=python.exe"
if exist "%USERPROFILE%\miniconda3\envs\env\python.exe" set "CONDA_PY=%USERPROFILE%\miniconda3\envs\env\python.exe"
if exist "C:\ProgramData\miniconda3\envs\env\python.exe" set "CONDA_PY=C:\ProgramData\miniconda3\envs\env\python.exe"

echo 1. Target Python: %CONDA_PY%
"%CONDA_PY%" --version

echo.
echo 2. Ensuring required packages (PyQt6, cyclonedds, numpy, pyinstaller)...
"%CONDA_PY%" -m pip install PyQt6 cyclonedds numpy pyinstaller

echo.
echo 3. Building Standalone Windows Portable Application...
:: Included hidden imports (_socket, socket, select, _ssl, multiprocessing) to fix ModuleNotFoundError: No module named '_socket'
"%CONDA_PY%" -m PyInstaller --noconfirm --onedir --windowed --name ROS2_DDS_Viewer --hidden-import _socket --hidden-import socket --hidden-import select --hidden-import _ssl --hidden-import multiprocessing --collect-all PyQt6 --collect-all cyclonedds --add-data "dds_config.xml;." main_gui.py

if errorlevel 1 (
    echo.
    echo [ERROR] Build failed! Please check the output above.
    pause
    exit /b 1
)

echo 4. Copying deployment files (dds_config.xml)...
copy /Y dds_config.xml dist\ROS2_DDS_Viewer\ >nul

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

