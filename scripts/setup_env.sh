#!/usr/bin/env bash
set -eo pipefail
PROJECT_ROOT="/home/zonesion/Desktop/rt_robot_competition_2026"
source /opt/ros/noetic/setup.bash
if [ -f "$PROJECT_ROOT/ros_ws/devel/setup.bash" ]; then
  source "$PROJECT_ROOT/ros_ws/devel/setup.bash"
fi
export RT_ROBOT_PROJECT_ROOT="$PROJECT_ROOT"
export ROS_LOG_DIR="$PROJECT_ROOT/logs/ros"
echo "RT_ROBOT_PROJECT_ROOT=$RT_ROBOT_PROJECT_ROOT"
