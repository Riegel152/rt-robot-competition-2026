#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
HZ_SECONDS="${HZ_SECONDS:-2}"
MAIX_IP="${MAIX_IP:-10.103.141.1}"
FAIL=0

cd "$PROJECT_ROOT"
set +u
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null 2>&1 || true
set -u

section() {
  printf '\n== %s ==\n' "$1"
}

ok() {
  printf '[OK] %s\n' "$1"
}

warn() {
  printf '[WARN] %s\n' "$1"
}

missing() {
  printf '[MISSING] %s\n' "$1"
  FAIL=1
}

topic_exists() {
  rostopic list 2>/dev/null | grep -qx "$1"
}

node_exists() {
  rosnode list 2>/dev/null | grep -qx "$1"
}

check_topic() {
  local topic="$1"
  if topic_exists "$topic"; then
    ok "$topic exists"
    rostopic info "$topic" || true
    timeout "$HZ_SECONDS" rostopic hz "$topic" || true
  else
    missing "$topic is not present"
  fi
}

section "USB and Network"
lsusb | grep -iE '359f|maix|1a86|10c4|0483|2109' || true
ip -br addr | grep -E '10\.103|enx|usb|192\.168\.2' || true

if ip -br addr | grep -q '10\.103\.141\.100'; then
  ok "RK MaixCAM USB network address 10.103.141.100 is present"
else
  missing "RK MaixCAM USB network address 10.103.141.100 is not present"
fi

if ping -c 1 -W 1 "$MAIX_IP" >/dev/null 2>&1; then
  ok "MaixCAM responds at $MAIX_IP"
else
  missing "MaixCAM does not respond at $MAIX_IP"
fi

section "LiDAR Device"
if [ -e /dev/wheeltec_lidar ]; then
  ok "/dev/wheeltec_lidar exists"
  ls -l /dev/wheeltec_lidar || true
else
  missing "/dev/wheeltec_lidar does not exist"
fi

shopt -s nullglob
TTY_DEVICES=(/dev/ttyUSB* /dev/ttyACM*)
if [ "${#TTY_DEVICES[@]}" -gt 0 ]; then
  ok "serial devices found: ${TTY_DEVICES[*]}"
  for dev in "${TTY_DEVICES[@]}"; do
    ls -l "$dev" || true
    udevadm info --query=property --name="$dev" 2>/dev/null | grep -E 'ID_MODEL=|ID_VENDOR=|ID_SERIAL=|DEVNAME=' || true
  done
else
  missing "no /dev/ttyUSB* or /dev/ttyACM* serial devices found"
fi

section "ROS Core"
if rosnode list >/dev/null 2>&1; then
  ok "ROS master is reachable"
  rosnode list | sort || true
else
  missing "ROS master is not reachable"
fi

section "Live Topic Gates"
check_topic /vision/detections
check_topic /vision/target

if topic_exists /scan; then
  ok "/scan is already live"
  timeout "$HZ_SECONDS" rostopic hz /scan || true
else
  warn "/scan is not live yet"
fi

if topic_exists /base/state && topic_exists /odom && topic_exists /tf; then
  ok "base feedback topics are live"
else
  warn "base feedback topics are not all live: need /base/state, /odom, and /tf"
fi

section "Motion Safety"
if topic_exists /cmd_vel; then
  rostopic info /cmd_vel || true
  warn "/cmd_vel exists; confirm it is expected before connecting motors"
else
  ok "/cmd_vel is absent; no active chassis command topic in current graph"
fi

if node_exists /stm32_serial_bridge; then
  warn "/stm32_serial_bridge is already running"
else
  ok "/stm32_serial_bridge is not running"
fi

section "Next Commands"
cat <<'EOF'
When the real N10P LiDAR is connected:
  ./scripts/start_slam_mapping.sh start_lidar:=true lidar_serial_port:=/dev/wheeltec_lidar

When the real STM32 serial device is known:
  roslaunch rt_robot_stm32_bridge stm32_bridge.launch port:=/dev/<actual_tty>

For safe command arbitration after STM32 feedback is live:
  ./scripts/start_cmd_vel_mux.sh

For software-only integration regression:
  ./scripts/smoke_integrated_with_mocks.sh
EOF

exit "$FAIL"
