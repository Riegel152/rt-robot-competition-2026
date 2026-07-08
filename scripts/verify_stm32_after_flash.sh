#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
STM32_PORT="${STM32_PORT:-/dev/ttyCH341USB0}"
BAUDRATE="${BAUDRATE:-115200}"
SAMPLE_SECONDS="${SAMPLE_SECONDS:-5}"
BRIDGE_SETTLE_SECONDS="${BRIDGE_SETTLE_SECONDS:-4}"
READINESS_SAMPLE_SECONDS="${READINESS_SAMPLE_SECONDS:-2}"
COMMAND_TOPIC="${COMMAND_TOPIC:-/rt_robot_verify_unused_cmd_vel}"
KEEP_BRIDGE_RUNNING="${KEEP_BRIDGE_RUNNING:-0}"
BRIDGE_PID=""

cd "$PROJECT_ROOT"
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null
source "$PROJECT_ROOT/scripts/lib_serial_helpers.sh"

cleanup_bridge() {
  if [ "$KEEP_BRIDGE_RUNNING" = "1" ]; then
    return
  fi
  rosnode kill /stm32_serial_bridge >/dev/null 2>&1 || true
  pkill -f 'roslaunch rt_robot_stm32_bridge stm32_bridge.launch' >/dev/null 2>&1 || true
  pkill -f 'stm32_serial_bridge.py' >/dev/null 2>&1 || true
}

trap cleanup_bridge EXIT

echo "== Serial Device =="
if [ ! -e "$STM32_PORT" ]; then
  echo "missing STM32_PORT: $STM32_PORT"
  exit 2
fi
if rt_robot_is_lidar_serial "$STM32_PORT"; then
  echo "refusing to use LiDAR port as STM32_PORT: $STM32_PORT"
  echo "Replug/check the STM32 USB-UART until a separate /dev/ttyCH341USB* or /dev/ttyUSB* device appears."
  exit 2
fi
ls -l "$STM32_PORT"
udevadm info --query=property --name="$STM32_PORT" 2>/dev/null | \
  grep -E 'DEVNAME=|ID_VENDOR=|ID_MODEL=|ID_SERIAL=|ID_USB_DRIVER=' || true

echo
echo "== Passive Serial Sample =="
python3 - "$STM32_PORT" "$BAUDRATE" "$SAMPLE_SECONDS" <<'PY'
import sys
import time
import serial

port = sys.argv[1]
baud = int(sys.argv[2])
seconds = float(sys.argv[3])

ser = serial.Serial(port=port, baudrate=baud, timeout=0.1, write_timeout=0.2)
deadline = time.time() + seconds
data = bytearray()
while time.time() < deadline:
    chunk = ser.read(256)
    if chunk:
        data.extend(chunk)
ser.close()

print("passive_bytes=%d" % len(data))
if data:
    print("passive_text=%r" % data[:500].decode("utf-8", errors="replace"))
PY

echo
echo "== Start Bridge =="
pkill -f 'roslaunch rt_robot_stm32_bridge stm32_bridge.launch' 2>/dev/null || true
pkill -f 'stm32_serial_bridge.py' 2>/dev/null || true
mkdir -p logs
nohup roslaunch rt_robot_stm32_bridge stm32_bridge.launch \
  port:="$STM32_PORT" baudrate:="$BAUDRATE" command_topic:="$COMMAND_TOPIC" require_heartbeat:=true \
  > logs/stm32_bridge_after_flash.log 2>&1 < /dev/null &
BRIDGE_PID="$!"
echo "bridge_pid=$BRIDGE_PID"
echo "command_topic=$COMMAND_TOPIC"
echo "keep_bridge_running=$KEEP_BRIDGE_RUNNING"
echo "bridge_settle_seconds=$BRIDGE_SETTLE_SECONDS"
sleep "$BRIDGE_SETTLE_SECONDS"

echo
echo "== ROS Samples =="
timeout "$SAMPLE_SECONDS" rostopic echo -n 1 /stm32/bridge_status || true
timeout "$SAMPLE_SECONDS" rostopic echo -n 1 /base/state || true
timeout "$SAMPLE_SECONDS" rostopic echo -n 1 /odom || true

echo
echo "== Readiness =="
STM32_PORT="$STM32_PORT" SAMPLE_SECONDS="$READINESS_SAMPLE_SECONDS" ./scripts/check_stm32_readiness.sh
