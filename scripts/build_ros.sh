#!/usr/bin/env bash
set -eo pipefail
PROJECT_ROOT="/home/zonesion/Desktop/rt_robot_competition_2026"
source /opt/ros/noetic/setup.bash
cd "$PROJECT_ROOT/ros_ws"
catkin_make
