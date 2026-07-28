@echo off
title Configure Windows Firewall for ROS 2 DDS Viewer
echo Opening Windows Firewall Ports for ROS 2 DDS (7400-7600 UDP)...

netsh advfirewall firewall add rule name="ROS2_DDS_UDP_In" dir=in action=allow protocol=UDP localport=7400-7600 >nul 2>&1
netsh advfirewall firewall add rule name="ROS2_DDS_UDP_Out" dir=out action=allow protocol=UDP localport=7400-7600 >nul 2>&1

echo Firewall rules added successfully!
pause
