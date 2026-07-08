#!/usr/bin/env bash
set -eo pipefail
PROJECT_ROOT="/home/zonesion/Desktop/rt_robot_competition_2026"
source "$PROJECT_ROOT/scripts/setup_env.sh"
roslaunch rt_robot_lidar n10p.launch "$@"
