#!/usr/bin/env bash
# TurtleBot3 Gazebo simulation + Nav2 with a prebuilt map + AMCL (navigation).
# Drive it from Windows with ROS 2 DDS Viewer in "Nav2 導航" mode (set 2D Pose Estimate first).
#
# Usage (in WSL):
#   bash scripts/wsl/tb3_nav.sh [domain_id] [fastdds|cyclone]
#
# Needs: ros-humble-nav2-bringup, ros-humble-turtlebot3-gazebo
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

echo "Navigation simulation: ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW=$RMW_IMPLEMENTATION"
echo "Viewer: 模式 = Nav2 導航, Domain = $DOMAIN, RMW = $RMW, Nav2 版本 = Humble"
exec ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False
