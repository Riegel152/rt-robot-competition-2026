#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
STM32_PORT="${STM32_PORT:-}"
BASE_STATE_TOPIC="${BASE_STATE_TOPIC:-/base/state}"
ODOM_TOPIC="${ODOM_TOPIC:-/odom}"
TF_TOPIC="${TF_TOPIC:-/tf}"
STATUS_TOPIC="${STATUS_TOPIC:-/stm32/bridge_status}"
ODOM_FRAME="${ODOM_FRAME:-odom}"
BASE_FRAME="${BASE_FRAME:-base_link}"
SAMPLE_SECONDS="${SAMPLE_SECONDS:-3}"
ROS_QUERY_TIMEOUT_SECONDS="${ROS_QUERY_TIMEOUT_SECONDS:-3}"
TF_PROBE_TIMEOUT_SECONDS="${TF_PROBE_TIMEOUT_SECONDS:-8}"
FAIL=0

cd "$PROJECT_ROOT"
set +u
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null 2>&1 || true
set -u
source "$PROJECT_ROOT/scripts/lib_serial_helpers.sh"

section() {
  printf '\n== %s ==\n' "$1"
}

pass() {
  printf '[PASS] %s\n' "$1"
}

warn() {
  printf '[WARN] %s\n' "$1"
}

missing() {
  printf '[MISSING] %s\n' "$1"
  FAIL=1
}

topic_exists() {
  timeout -k 1s "${ROS_QUERY_TIMEOUT_SECONDS}s" rostopic list 2>/dev/null | grep -qx "$1"
}

node_exists() {
  timeout -k 1s "${ROS_QUERY_TIMEOUT_SECONDS}s" rosnode list 2>/dev/null | grep -qx "$1"
}

topic_sample_text() {
  timeout -k 1s "${SAMPLE_SECONDS}s" rostopic echo -n 1 "$1" 2>/dev/null || true
}

json_status_field() {
  local topic="$1"
  local key="$2"

  timeout -k 1s "${SAMPLE_SECONDS}s" python3 - "$topic" "$key" <<'PY' 2>/dev/null || true
import json
import sys
import time

import rospy
from std_msgs.msg import String

topic = sys.argv[1]
key = sys.argv[2]
messages = []

def on_msg(msg):
    messages.append(msg.data)

rospy.init_node("stm32_readiness_status_field", anonymous=True, disable_signals=True)
sub = rospy.Subscriber(topic, String, on_msg, queue_size=5)
deadline = time.time() + 1.5
while time.time() < deadline and not messages and not rospy.is_shutdown():
    time.sleep(0.05)

if not messages:
    sys.exit(1)

try:
    value = json.loads(messages[-1]).get(key, "")
except Exception:
    sys.exit(1)

if isinstance(value, bool):
    print("true" if value else "false")
elif value is None:
    print("")
else:
    print(value)
PY
}

positive_int() {
  case "${1:-}" in
    ''|*[!0-9]*)
      return 1
      ;;
    *)
      [ "$1" -gt 0 ]
      ;;
  esac
}

STM32_BRIDGE_MODE=""
STM32_BRIDGE_SERIAL_READY=""
STM32_BRIDGE_RX_LINE_COUNT=""
STM32_BRIDGE_BASE_STATE_COUNT=""

load_stm32_bridge_status() {
  if ! topic_exists "$STATUS_TOPIC"; then
    return
  fi
  STM32_BRIDGE_MODE="$(json_status_field "$STATUS_TOPIC" mode)"
  STM32_BRIDGE_SERIAL_READY="$(json_status_field "$STATUS_TOPIC" serial_ready)"
  STM32_BRIDGE_RX_LINE_COUNT="$(json_status_field "$STATUS_TOPIC" rx_line_count)"
  STM32_BRIDGE_BASE_STATE_COUNT="$(json_status_field "$STATUS_TOPIC" base_state_count)"
}

stm32_bridge_is_mock_or_unproven() {
  case "$STM32_BRIDGE_MODE" in
    force_mock|mock_without_serial|serial_open_failed)
      return 0
      ;;
  esac
  [ "$STM32_BRIDGE_SERIAL_READY" = "false" ]
}

stm32_bridge_has_real_feedback() {
  [ "$STM32_BRIDGE_MODE" = "serial" ] &&
    [ "$STM32_BRIDGE_SERIAL_READY" = "true" ] &&
    positive_int "$STM32_BRIDGE_RX_LINE_COUNT" &&
    positive_int "$STM32_BRIDGE_BASE_STATE_COUNT"
}

sample_topic() {
  local topic="$1"
  local label="$2"
  local sample

  if topic_exists "$topic"; then
    sample="$(topic_sample_text "$topic")"
    if [ -n "$sample" ]; then
      pass "$label topic has a sample: $topic"
      printf '%s\n' "$sample"
    else
      missing "$label topic exists but no sample arrived within ${SAMPLE_SECONDS}s: $topic"
    fi
  else
    missing "$label topic is missing: $topic"
  fi
}

check_tf() {
  local target_frame="$1"
  local source_frame="$2"
  local label="$3"

  if timeout -k 1s "${TF_PROBE_TIMEOUT_SECONDS}s" python3 - "$target_frame" "$source_frame" <<'PY' >/tmp/rt_robot_stm32_tf_check.txt 2>&1; then
import sys
import time

import rospy
import tf2_ros

target = sys.argv[1]
source = sys.argv[2]

rospy.init_node("stm32_readiness_tf_probe", anonymous=True, disable_signals=True)
buffer = tf2_ros.Buffer()
listener = tf2_ros.TransformListener(buffer)

deadline = time.time() + 3.0
last_error = ""
while time.time() < deadline and not rospy.is_shutdown():
    try:
        transform = buffer.lookup_transform(target, source, rospy.Time(0), rospy.Duration(0.1))
        t = transform.transform.translation
        r = transform.transform.rotation
        print("TF_OK target=%s source=%s xyz=%.4f,%.4f,%.4f quat=%.4f,%.4f,%.4f,%.4f" % (
            target, source, t.x, t.y, t.z, r.x, r.y, r.z, r.w
        ))
        sys.exit(0)
    except Exception as exc:
        last_error = str(exc)
        time.sleep(0.05)

print("TF_MISSING target=%s source=%s error=%s" % (target, source, last_error))
sys.exit(2)
PY
    pass "$label TF is available: $target_frame -> $source_frame"
    cat /tmp/rt_robot_stm32_tf_check.txt
  else
    missing "$label TF is missing: $target_frame -> $source_frame"
    cat /tmp/rt_robot_stm32_tf_check.txt
  fi
}

section "Static Files"
if [ -f "$PROJECT_ROOT/ros_ws/src/rt_robot_stm32_bridge/launch/stm32_bridge.launch" ]; then
  pass "stm32_bridge.launch exists"
else
  missing "stm32_bridge.launch is missing"
fi

if [ -f "$PROJECT_ROOT/ros_ws/src/rt_robot_stm32_bridge/scripts/stm32_serial_bridge.py" ]; then
  pass "stm32_serial_bridge.py exists"
else
  missing "stm32_serial_bridge.py is missing"
fi

section "Python Dependencies"
if python3 - <<'PY' >/dev/null 2>&1
import serial
PY
then
  pass "pyserial is importable"
else
  missing "pyserial is not importable"
fi

section "Serial Devices"
mapfile -t TTY_DEVICES < <(rt_robot_all_serial_devices)
mapfile -t STM32_CANDIDATES < <(rt_robot_stm32_serial_candidates)
if [ "${#TTY_DEVICES[@]}" -gt 0 ]; then
  pass "serial devices found: ${TTY_DEVICES[*]}"
  for dev in "${TTY_DEVICES[@]}"; do
    rt_robot_describe_serial_device "$dev"
  done
else
  missing "no /dev/ttyUSB*, /dev/ttyACM*, or /dev/ttyCH341USB* serial devices found"
fi

if [ "${#STM32_CANDIDATES[@]}" -gt 0 ]; then
  pass "STM32 candidate serial devices after excluding LiDAR: ${STM32_CANDIDATES[*]}"
else
  missing "no STM32 candidate serial devices found after excluding LiDAR port $(rt_robot_lidar_port)"
fi

if [ -d /dev/serial/by-id ]; then
  echo
  echo "serial by-id links:"
  ls -l /dev/serial/by-id || true
fi

if [ -n "$STM32_PORT" ]; then
  if [ -e "$STM32_PORT" ]; then
    if rt_robot_is_lidar_serial "$STM32_PORT"; then
      missing "configured STM32_PORT resolves to the LiDAR port, not STM32: $STM32_PORT"
    else
      pass "configured STM32_PORT exists and is not the LiDAR port: $STM32_PORT"
    fi
  else
    missing "configured STM32_PORT is missing: $STM32_PORT"
  fi
elif [ "${#STM32_CANDIDATES[@]}" -eq 1 ]; then
  warn "STM32_PORT is not set; one candidate is available: ${STM32_CANDIDATES[0]}"
else
  warn "STM32_PORT is not set"
fi

section "ROS Runtime"
if timeout -k 1s "${ROS_QUERY_TIMEOUT_SECONDS}s" rosnode list >/dev/null 2>&1; then
  pass "ROS master is reachable"
else
  missing "ROS master is not reachable"
fi

if node_exists /stm32_serial_bridge; then
  pass "/stm32_serial_bridge node is running"
else
  missing "/stm32_serial_bridge node is not running"
fi

section "Bridge Status"
if topic_exists "$STATUS_TOPIC"; then
  pass "STM32 bridge status topic exists: $STATUS_TOPIC"
  load_stm32_bridge_status
  echo "bridge_mode=${STM32_BRIDGE_MODE:-unknown}"
  echo "serial_ready=${STM32_BRIDGE_SERIAL_READY:-unknown}"
  echo "rx_line_count=${STM32_BRIDGE_RX_LINE_COUNT:-unknown}"
  echo "base_state_count=${STM32_BRIDGE_BASE_STATE_COUNT:-unknown}"
  if stm32_bridge_has_real_feedback; then
    pass "STM32 bridge is receiving real serial base_state feedback"
  elif stm32_bridge_is_mock_or_unproven; then
    missing "STM32 bridge is not real feedback mode: mode=${STM32_BRIDGE_MODE:-unknown} serial_ready=${STM32_BRIDGE_SERIAL_READY:-unknown}"
  else
    missing "STM32 bridge has not received real base_state lines yet"
  fi
else
  missing "STM32 bridge status topic is missing: $STATUS_TOPIC"
fi

section "Chassis Feedback Topics"
sample_topic "$BASE_STATE_TOPIC" "base state"
sample_topic "$ODOM_TOPIC" "odometry"
if topic_exists "$TF_TOPIC"; then
  pass "TF topic exists: $TF_TOPIC"
else
  missing "TF topic is missing: $TF_TOPIC"
fi
check_tf "$ODOM_FRAME" "$BASE_FRAME" "odom-to-base"

if ! stm32_bridge_has_real_feedback; then
  warn "Any /base/state, /odom, or odom TF samples above are not accepted as real STM32 evidence until bridge_mode=serial, serial_ready=true, and real RX/base_state counts increase."
fi

section "Next Commands"
cat <<EOF
When the STM32 serial device is visible:
  STM32_PORT=/dev/<actual_tty> ./scripts/check_stm32_readiness.sh

To wait while replugging the STM32 USB-UART:
  TIMEOUT_SECONDS=60 ./scripts/wait_for_stm32_usb.sh

If only /dev/ttyACM0 appears and ROLE_HINT=known_lidar is shown, that port is
the LiDAR, not the STM32. Replug/check the STM32 USB-UART until another
/dev/ttyCH341USB* or /dev/ttyUSB* device appears.

To start the RK bridge after choosing the port:
  roslaunch rt_robot_stm32_bridge stm32_bridge.launch port:=/dev/<actual_tty>

Before any real motion test:
  - Lift the robot or disable motors.
  - Confirm /base/state, /odom, and odom -> base_link TF are live.
  - Only then enable cmd_vel_mux with ROBOT_SAFE_TO_MOVE=1.
EOF

if [ "$FAIL" -eq 0 ]; then
  printf '\nSTM32_READINESS_OK\n'
else
  printf '\nSTM32_READINESS_NOT_READY\n'
fi

exit "$FAIL"
