#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
HZ_SECONDS="${HZ_SECONDS:-5}"

cd "$PROJECT_ROOT"
set +u
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null 2>&1 || true
set -u

section() {
  printf '\n== %s ==\n' "$1"
}

topic_exists() {
  rostopic list 2>/dev/null | grep -qx "$1"
}

topic_info() {
  local topic="$1"
  printf '\n-- %s --\n' "$topic"
  if topic_exists "$topic"; then
    rostopic info "$topic" || true
    timeout "$HZ_SECONDS" rostopic hz "$topic" || true
    timeout 3 rostopic echo -n 1 "$topic" || true
  else
    echo "missing"
  fi
}

section "Devices"
ls -l /dev/wheeltec_lidar /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || true
lsusb | grep -iE '359f|maix|1a86|10c4|0483|2109' || true
ip -br addr | grep -E '10\.103|enx|usb|192\.168\.2' || true

section "ROS Nodes"
rosnode list 2>/dev/null | sort || true

section "ROS Topics"
rostopic list 2>/dev/null | sort || true

section "Subsystem Topics"
topic_info /scan
topic_info /vision/detections
topic_info /vision/target
topic_info /vision/reaction_cmd_vel
topic_info /nav/cmd_vel
topic_info /base/state
topic_info /odom
topic_info /tf
topic_info /cmd_vel_mux/status
topic_info /cmd_vel

section "Processes"
ps -ef | grep -E 'roscore|rosmaster|roslaunch|lslidar|maixcampro|stm32|slam|gmapping|cartographer|move_base|amcl|cmd_vel_mux|vision_reaction|rviz' | grep -v grep || true
