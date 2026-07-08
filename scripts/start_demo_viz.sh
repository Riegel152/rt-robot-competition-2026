#!/usr/bin/env bash
set -eo pipefail
PROJECT_ROOT="/home/zonesion/Desktop/rt_robot_competition_2026"
source "$PROJECT_ROOT/scripts/setup_env.sh"
if [ -z "${DISPLAY:-}" ]; then
  export DISPLAY=:0
fi
if [ -z "${XAUTHORITY:-}" ] && [ -f /home/zonesion/.Xauthority ]; then
  export XAUTHORITY=/home/zonesion/.Xauthority
fi
if [ -z "${XDG_RUNTIME_DIR:-}" ] && [ -d /run/user/1001 ]; then
  export XDG_RUNTIME_DIR=/run/user/1001
fi
if [ -z "${DBUS_SESSION_BUS_ADDRESS:-}" ] && [ -S /run/user/1001/bus ]; then
  export DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1001/bus
fi
if [ -z "${XDG_CONFIG_HOME:-}" ]; then
  export XDG_CONFIG_HOME=/tmp/rt_robot_rqt_config
fi
if [ -z "${XDG_DATA_HOME:-}" ]; then
  export XDG_DATA_HOME=/tmp/rt_robot_rqt_data
fi
mkdir -p "$XDG_CONFIG_HOME" "$XDG_DATA_HOME"
export QT_X11_NO_MITSHM=1
ROSLAUNCH_ARGS=()
if [ -e /dev/wheeltec_lidar ] || [ -e /dev/ttyACM0 ]; then
  ROSLAUNCH_ARGS+=(use_real_lidar:=true)
fi
roslaunch rt_robot_bringup demo_viz.launch "${ROSLAUNCH_ARGS[@]}"
