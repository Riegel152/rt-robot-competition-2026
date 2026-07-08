#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
MAIX_IP="${MAIX_IP:-10.103.141.1}"
RK_USB_IP="${RK_USB_IP:-10.103.141.100}"
MAIX_INSTALLER_URL="${MAIX_INSTALLER_URL:-http://${RK_USB_IP}:18080/install_maixcampro_from_rk.sh}"
STM32_PORT="${STM32_PORT:-/dev/ttyCH341USB0}"
SAMPLE_SECONDS="${SAMPLE_SECONDS:-3}"
ROS_QUERY_TIMEOUT_SECONDS="${ROS_QUERY_TIMEOUT_SECONDS:-3}"
TF_PROBE_TIMEOUT_SECONDS="${TF_PROBE_TIMEOUT_SECONDS:-6}"
STRING_STATUS_TIMEOUT_SECONDS="${STRING_STATUS_TIMEOUT_SECONDS:-6}"
WRITE_RECORD=0
RECORD_FILE=""

usage() {
  cat <<'EOF'
Usage: ./scripts/check_three_part_status.sh [--write-record] [--record-file=PATH]

Read-only field status summary for the three integration parts:
  1. LiDAR SLAM/navigation prerequisites
  2. MaixCAM Pro vision bridge and samples
  3. STM32 chassis serial/odom prerequisites

This script does not start nodes and does not publish motion commands.
EOF
}

for arg in "$@"; do
  case "$arg" in
    --write-record)
      WRITE_RECORD=1
      ;;
    --record-file=*)
      WRITE_RECORD=1
      RECORD_FILE="${arg#*=}"
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "unknown argument: $arg" >&2
      usage >&2
      exit 2
      ;;
  esac
done

cd "$PROJECT_ROOT"
set +u
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null 2>&1 || true
set -u
source "$PROJECT_ROOT/scripts/lib_serial_helpers.sh"
source "$PROJECT_ROOT/scripts/lib_laser_tf_args.sh"

PASS_COUNT=0
WARN_COUNT=0
MISSING_COUNT=0

section() {
  printf '\n## %s\n' "$1"
}

pass() {
  PASS_COUNT=$((PASS_COUNT + 1))
  printf -- '- [PASS] %s\n' "$1"
}

warn() {
  WARN_COUNT=$((WARN_COUNT + 1))
  printf -- '- [WARN] %s\n' "$1"
}

missing() {
  MISSING_COUNT=$((MISSING_COUNT + 1))
  printf -- '- [MISSING] %s\n' "$1"
}

info() {
  printf -- '- [INFO] %s\n' "$1"
}

topic_exists() {
  timeout -k 1s "${ROS_QUERY_TIMEOUT_SECONDS}s" rostopic list 2>/dev/null | grep -qx "$1"
}

node_exists() {
  timeout -k 1s "${ROS_QUERY_TIMEOUT_SECONDS}s" rosnode list 2>/dev/null | grep -qx "$1"
}

topic_sample() {
  timeout -k 1s "${SAMPLE_SECONDS}s" rostopic echo -n 1 "$1" 2>/dev/null || true
}

require_topic_sample() {
  local topic="$1"
  local label="$2"
  local sample

  if ! topic_exists "$topic"; then
    missing "$label: $topic is missing"
    return
  fi
  sample="$(topic_sample "$topic")"
  if [ -n "$sample" ]; then
    pass "$label: $topic produced a sample"
  else
    missing "$label: $topic exists but produced no sample within ${SAMPLE_SECONDS}s"
  fi
}

optional_topic_sample() {
  local topic="$1"
  local label="$2"
  local sample

  if ! topic_exists "$topic"; then
    warn "$label: $topic is not live"
    return
  fi
  sample="$(topic_sample "$topic")"
  if [ -n "$sample" ]; then
    pass "$label: $topic produced a sample"
  else
    warn "$label: $topic exists but produced no sample within ${SAMPLE_SECONDS}s"
  fi
}

check_tf() {
  local target_frame="$1"
  local source_frame="$2"
  local label="$3"

  if timeout -k 1s "${TF_PROBE_TIMEOUT_SECONDS}s" python3 - "$target_frame" "$source_frame" <<'PY' >/tmp/rt_robot_three_part_tf.txt 2>&1; then
import sys
import time

import rospy
import tf2_ros

target = sys.argv[1]
source = sys.argv[2]

rospy.init_node("three_part_status_tf_probe", anonymous=True, disable_signals=True)
buffer = tf2_ros.Buffer()
listener = tf2_ros.TransformListener(buffer)

deadline = time.time() + 2.0
last_error = ""
while time.time() < deadline and not rospy.is_shutdown():
    try:
        buffer.lookup_transform(target, source, rospy.Time(0), rospy.Duration(0.1))
        sys.exit(0)
    except Exception as exc:
        last_error = str(exc)
        time.sleep(0.05)

print(last_error)
sys.exit(2)
PY
    pass "$label TF is available: $target_frame -> $source_frame"
  else
    missing "$label TF is missing: $target_frame -> $source_frame"
    sed -n '1,2p' /tmp/rt_robot_three_part_tf.txt 2>/dev/null | sed 's/^/  /' || true
  fi
}

sample_string_status() {
  local topic="$1"
  local label="$2"

  timeout -k 1s "${STRING_STATUS_TIMEOUT_SECONDS}s" python3 - "$topic" "$SAMPLE_SECONDS" "$label" <<'PY'
import json
import sys
import time

import rospy
from std_msgs.msg import String

topic = sys.argv[1]
seconds = float(sys.argv[2])
label = sys.argv[3]
messages = []

def on_msg(msg):
    messages.append(msg.data)

rospy.init_node("three_part_status_string_probe", anonymous=True, disable_signals=True)
sub = rospy.Subscriber(topic, String, on_msg, queue_size=5)
deadline = time.time() + seconds
while time.time() < deadline and not messages and not rospy.is_shutdown():
    time.sleep(0.05)

if not messages:
    print("[WARN] %s: no status sample from %s" % (label, topic))
    sys.exit(1)

data = messages[-1]
try:
    obj = json.loads(data)
except Exception:
    print("[INFO] %s raw: %s" % (label, data[:220]))
    sys.exit(0)

keys = [
    "state", "connected", "message_count", "detection_count",
    "serial_ready", "mode", "tx_count", "rx_line_count",
    "base_state_count", "heartbeat_ok", "last_error",
]
parts = []
for key in keys:
    if key in obj:
        parts.append("%s=%r" % (key, obj[key]))
print("[INFO] %s: %s" % (label, " ".join(parts) if parts else data[:220]))
PY
}

topic_has_sample() {
  [ -n "$(topic_sample "$1")" ]
}

json_status_field() {
  local topic="$1"
  local key="$2"

  timeout -k 1s "${STRING_STATUS_TIMEOUT_SECONDS}s" python3 - "$topic" "$SAMPLE_SECONDS" "$key" <<'PY' 2>/dev/null || true
import json
import sys
import time

import rospy
from std_msgs.msg import String

topic = sys.argv[1]
seconds = float(sys.argv[2])
key = sys.argv[3]
messages = []

def on_msg(msg):
    messages.append(msg.data)

rospy.init_node("three_part_status_json_field", anonymous=True, disable_signals=True)
sub = rospy.Subscriber(topic, String, on_msg, queue_size=5)
deadline = time.time() + seconds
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
  STM32_BRIDGE_MODE=""
  STM32_BRIDGE_SERIAL_READY=""
  STM32_BRIDGE_RX_LINE_COUNT=""
  STM32_BRIDGE_BASE_STATE_COUNT=""
  if ! topic_exists /stm32/bridge_status; then
    return
  fi
  STM32_BRIDGE_MODE="$(json_status_field /stm32/bridge_status mode)"
  STM32_BRIDGE_SERIAL_READY="$(json_status_field /stm32/bridge_status serial_ready)"
  STM32_BRIDGE_RX_LINE_COUNT="$(json_status_field /stm32/bridge_status rx_line_count)"
  STM32_BRIDGE_BASE_STATE_COUNT="$(json_status_field /stm32/bridge_status base_state_count)"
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

run_summary() {
  printf '# RT Robot Three-Part Status\n\n'
  printf -- '- Generated: %s\n' "$(date -Is)"
  printf -- '- Project: %s\n' "$PROJECT_ROOT"
  printf -- '- Sample window: %ss\n' "$SAMPLE_SECONDS"

  section "Runtime"
  if timeout -k 1s "${ROS_QUERY_TIMEOUT_SECONDS}s" rosnode list >/dev/null 2>&1; then
    pass "ROS master is reachable"
  else
    missing "ROS master is not reachable"
  fi
  load_stm32_bridge_status

  section "Part 1: LiDAR SLAM And Navigation"
  if [ -e /dev/wheeltec_lidar ]; then
    pass "LiDAR alias exists: $(ls -l /dev/wheeltec_lidar 2>/dev/null)"
  else
    missing "LiDAR alias is missing: /dev/wheeltec_lidar"
  fi
  require_topic_sample /scan "LiDAR scan"
  rt_robot_load_laser_mount_config
  if [ "${LIDAR_MOUNT_MEASURED:-0}" = "1" ]; then
    pass "LiDAR mount transform is marked measured: $(rt_robot_laser_mount_config)"
  else
    warn "LiDAR mount transform uses bring-up defaults; measure and update $(rt_robot_laser_mount_config)"
  fi
  check_tf "$BASE_FRAME" "$LASER_FRAME" "base-to-laser"
  if topic_has_sample /odom; then
    if stm32_bridge_is_mock_or_unproven; then
      warn "odometry for SLAM: /odom produced a sample, but STM32 bridge is not real feedback mode (mode=${STM32_BRIDGE_MODE:-unknown}, serial_ready=${STM32_BRIDGE_SERIAL_READY:-unknown})"
    else
      pass "odometry for SLAM: /odom produced a sample"
    fi
  else
    missing "odometry for SLAM: /odom is missing or produced no sample within ${SAMPLE_SECONDS}s"
  fi
  check_tf odom base_link "odom-to-base"
  if stm32_bridge_is_mock_or_unproven && topic_has_sample /odom; then
    warn "odom-to-base may be from mock STM32 bridge; use only for bench SLAM software tests until real serial feedback is live"
  fi
  optional_topic_sample /map "SLAM map"
  optional_topic_sample /nav/cmd_vel "navigation output"

  section "Part 2: MaixCAM Pro Vision"
  if ip -br addr 2>/dev/null | grep -q "$RK_USB_IP"; then
    pass "RK MaixCAM USB IP is present: $RK_USB_IP"
  else
    missing "RK MaixCAM USB IP is missing: $RK_USB_IP"
  fi
  if ping -c 1 -W 1 "$MAIX_IP" >/dev/null 2>&1; then
    pass "MaixCAM responds to ping: $MAIX_IP"
  else
    missing "MaixCAM does not respond to ping: $MAIX_IP"
  fi
  if ss -tn 2>/dev/null | grep -q 'ESTAB.*:9100'; then
    pass "MaixCAM bridge has an established TCP client"
  elif ss -ltn 2>/dev/null | grep -q ':9100'; then
    warn "MaixCAM bridge is listening on 9100 but no TCP client is established"
  else
    missing "MaixCAM bridge is not listening on 9100"
  fi
  optional_topic_sample /vision/bridge_status "vision bridge status"
  if topic_exists /vision/bridge_status; then
    sample_string_status /vision/bridge_status "vision bridge status" || true
  fi
  require_topic_sample /vision/reaction_cmd_vel "vision reaction command"
  optional_topic_sample /vision/detections "real detection stream"
  optional_topic_sample /vision/target "selected target stream"

  section "Part 3: STM32 Chassis"
  mapfile -t stm32_candidates < <(rt_robot_stm32_serial_candidates)
  if [ "${#stm32_candidates[@]}" -gt 0 ]; then
    pass "STM32 candidate serial devices: ${stm32_candidates[*]}"
  else
    missing "no STM32 serial candidate after excluding LiDAR"
  fi
  if [ -e "$STM32_PORT" ]; then
    if rt_robot_is_lidar_serial "$STM32_PORT"; then
      missing "STM32_PORT resolves to LiDAR, not STM32: $STM32_PORT"
    else
      pass "configured STM32_PORT exists and is not LiDAR: $STM32_PORT"
    fi
  else
    warn "configured STM32_PORT is not present: $STM32_PORT"
  fi
  if node_exists /stm32_serial_bridge; then
    pass "STM32 serial bridge node is running"
  else
    warn "STM32 serial bridge node is not running"
  fi
  optional_topic_sample /stm32/bridge_status "STM32 bridge status"
  if topic_exists /stm32/bridge_status; then
    sample_string_status /stm32/bridge_status "STM32 bridge status" || true
    info "STM32 bridge classification: mode=${STM32_BRIDGE_MODE:-unknown} serial_ready=${STM32_BRIDGE_SERIAL_READY:-unknown} rx_line_count=${STM32_BRIDGE_RX_LINE_COUNT:-unknown} base_state_count=${STM32_BRIDGE_BASE_STATE_COUNT:-unknown}"
  fi
  if stm32_bridge_has_real_feedback; then
    require_topic_sample /base/state "STM32 base feedback"
    require_topic_sample /odom "STM32 odometry"
    check_tf odom base_link "STM32 odom-to-base"
  else
    if topic_has_sample /base/state; then
      warn "STM32 base feedback: /base/state has a sample, but it is not accepted as real STM32 feedback yet"
    fi
    missing "STM32 real base feedback is not proven: need bridge mode=serial, serial_ready=true, and increasing RX/base_state counts"
    if topic_has_sample /odom; then
      warn "STM32 odometry: /odom has a sample, but it is not accepted as real STM32 odometry yet"
    fi
    missing "STM32 real odometry is not proven"
    if timeout -k 1s "${TF_PROBE_TIMEOUT_SECONDS}s" python3 - odom base_link <<'PY' >/dev/null 2>&1; then
import sys
import time

import rospy
import tf2_ros

target = sys.argv[1]
source = sys.argv[2]
rospy.init_node("three_part_status_mock_tf_probe", anonymous=True, disable_signals=True)
buffer = tf2_ros.Buffer()
listener = tf2_ros.TransformListener(buffer)
deadline = time.time() + 2.0
while time.time() < deadline and not rospy.is_shutdown():
    try:
        buffer.lookup_transform(target, source, rospy.Time(0), rospy.Duration(0.1))
        sys.exit(0)
    except Exception:
        time.sleep(0.05)
sys.exit(2)
PY
      warn "STM32 odom-to-base TF exists, but it is not accepted as real STM32 TF yet"
    fi
    missing "STM32 real odom-to-base TF is not proven"
  fi

  section "Immediate Next Actions"
  if [ "${#stm32_candidates[@]}" -gt 0 ]; then
    info "STM32: after loopback or RT-Thread task change, run: STM32_PORT=${stm32_candidates[0]} ./scripts/verify_stm32_chassis_pipeline.sh --quick --write-record"
  else
    info "STM32: replug USB-UART, then run: TIMEOUT_SECONDS=60 ./scripts/wait_for_stm32_usb.sh"
  fi
  if ss -tn 2>/dev/null | grep -q 'ESTAB.*:9100'; then
    info "MaixCAM: TCP client is connected; verify and select target with: ./scripts/verify_maixcampro_vision_pipeline.sh"
  elif ss -ltn 2>/dev/null | grep -q ':9100'; then
    info "MaixCAM: on MaixCAM run: wget -O - ${MAIX_INSTALLER_URL} | sh"
    info "MaixCAM: then verify on RK with: ./scripts/verify_maixcampro_vision_pipeline.sh"
  else
    info "MaixCAM: start RK bridge first: ./scripts/start_vision_stack_config.sh start_bridge:=true"
  fi
  info "SLAM: after /odom and odom->base_link are live, run ./scripts/verify_slam_navigation_pipeline.sh --start-mapping --write-record"
  info "Full integration: after any hardware action, run ./scripts/verify_three_part_integration_pipeline.sh --quick --write-record"

  section "Summary"
  printf -- '- PASS: %d\n' "$PASS_COUNT"
  printf -- '- WARN: %d\n' "$WARN_COUNT"
  printf -- '- MISSING: %d\n' "$MISSING_COUNT"
  if [ "$MISSING_COUNT" -eq 0 ]; then
    printf -- '- RESULT: READY_FOR_FULL_DEMO_CHECKS\n'
  else
    printf -- '- RESULT: NOT_READY\n'
  fi
}

if [ "$WRITE_RECORD" -eq 1 ]; then
  if [ -z "$RECORD_FILE" ]; then
    mkdir -p "$PROJECT_ROOT/docs/03_test_records"
    RECORD_FILE="$PROJECT_ROOT/docs/03_test_records/$(date +%Y-%m-%d_%H%M%S)_three_part_status.md"
  fi
  run_summary > "$RECORD_FILE"
  cat "$RECORD_FILE"
  printf '\nrecord: %s\n' "$RECORD_FILE"
else
  run_summary
fi
