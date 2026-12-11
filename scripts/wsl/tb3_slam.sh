#!/usr/bin/env bash
# TurtleBot3 Gazebo simulation + Nav2 + slam_toolbox (build a map while driving).
# Drive it from Windows with ROS 2 DDS Viewer in "SLAM 建圖" mode.
#
# Usage (in WSL):
#   bash scripts/wsl/tb3_slam.sh [domain_id] [fastdds|cyclone]
#
# Needs: ros-humble-nav2-bringup, ros-humble-turtlebot3-gazebo, ros-humble-slam-toolbox
#        (cyclone also needs ros-humble-rmw-cyclonedds-cpp)
set -e
DOMAIN=${1:-0}
RMW=${2:-fastdds}

source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:/opt/ros/humble/share/turtlebot3_gazebo/models
export ROS_DOMAIN_ID=$DOMAIN
case "$RMW" in
  cyclone) export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ;;
  *)       export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ;;
esac

echo "SLAM simulation: ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW=$RMW_IMPLEMENTATION"
echo "Viewer: 模式 = SLAM 建圖, Domain = $DOMAIN, RMW = $RMW, Nav2 版本 = Humble"
exec ros2 launch nav2_bringup tb3_simulation_launch.py slam:=True headless:=False
