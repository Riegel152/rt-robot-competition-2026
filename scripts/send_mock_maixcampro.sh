#!/usr/bin/env bash
set -eo pipefail
PROJECT_ROOT="/home/zonesion/Desktop/rt_robot_competition_2026"
python3 "$PROJECT_ROOT/ros_ws/src/rt_robot_vision_bridge/scripts/mock_maixcampro_sender.py" "$@"
