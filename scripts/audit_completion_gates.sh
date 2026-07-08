#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
MAIX_IP="${MAIX_IP:-10.103.141.1}"
HZ_SECONDS="${HZ_SECONDS:-3}"
ROS_QUERY_TIMEOUT_SECONDS="${ROS_QUERY_TIMEOUT_SECONDS:-3}"
TF_PROBE_TIMEOUT_SECONDS="${TF_PROBE_TIMEOUT_SECONDS:-8}"
WRITE_RECORD=0
RECORD_FILE=""

usage() {
  cat <<'EOF'
Usage: ./scripts/audit_completion_gates.sh [--write-record] [--record-file=PATH]

Audits the current live system against docs/05_completion_gates.md.
This script is read-only: it does not start nodes and does not publish motion.

Options:
  --write-record       Save the audit as a Markdown file under docs/03_test_records.
  --record-file=PATH   Save the audit to a specific file path.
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

PASS_COUNT=0
WARN_COUNT=0
MISSING_COUNT=0
FAIL=0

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
  FAIL=1
  printf -- '- [MISSING] %s\n' "$1"
}

info() {
  printf -- '- [INFO] %s\n' "$1"
}

have_command() {
  command -v "$1" >/dev/null 2>&1
}

topic_exists() {
  timeout -k 1s "${ROS_QUERY_TIMEOUT_SECONDS}s" rostopic list 2>/dev/null | grep -qx "$1"
}

node_exists() {
  timeout -k 1s "${ROS_QUERY_TIMEOUT_SECONDS}s" rosnode list 2>/dev/null | grep -qx "$1"
}

topic_type() {
  timeout -k 1s "${ROS_QUERY_TIMEOUT_SECONDS}s" rostopic type "$1" 2>/dev/null || true
}

topic_sample() {
  timeout -k 1s "${HZ_SECONDS}s" rostopic echo -n 1 "$1" 2>/dev/null || true
}

topic_has_sample() {
  [ -n "$(topic_sample "$1")" ]
}

json_status_field() {
  local topic="$1"
  local key="$2"

  timeout -k 1s "${HZ_SECONDS}s" python3 - "$topic" "$key" <<'PY' 2>/dev/null || true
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

rospy.init_node("rt_robot_audit_status_field", anonymous=True, disable_signals=True)
sub = rospy.Subscriber(topic, String, on_msg, queue_size=5)
deadline = time.time() + 2.0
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

tf_transform_available() {
  local from_frame="$1"
  local to_frame="$2"

  timeout -k 1s "${TF_PROBE_TIMEOUT_SECONDS}s" python3 - "$from_frame" "$to_frame" <<'PY' >/dev/null 2>&1
import sys
import time

import rospy
import tf2_ros

target = sys.argv[1]
source = sys.argv[2]

rospy.init_node("rt_robot_audit_tf_probe", anonymous=True, disable_signals=True)
buffer = tf2_ros.Buffer()
listener = tf2_ros.TransformListener(buffer)

deadline = time.time() + 3.0
while time.time() < deadline and not rospy.is_shutdown():
    try:
        buffer.lookup_transform(target, source, rospy.Time(0), rospy.Duration(0.1))
        sys.exit(0)
    except Exception:
        time.sleep(0.05)

sys.exit(2)
PY
}

require_tf_transform() {
  local from_frame="$1"
  local to_frame="$2"
  local label="$3"

  if tf_transform_available "$from_frame" "$to_frame"; then
    pass "$label TF is available: $from_frame -> $to_frame"
  else
    missing "$label TF is missing: $from_frame -> $to_frame"
  fi
}

require_topic() {
  local topic="$1"
  local label="$2"
  if topic_exists "$topic"; then
    local type_name
    type_name="$(topic_type "$topic")"
    if [ -n "$type_name" ]; then
      pass "$label: $topic is live ($type_name)"
    else
      pass "$label: $topic is live"
    fi
  else
    missing "$label: $topic is missing"
  fi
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
    local type_name
    type_name="$(topic_type "$topic")"
    if [ -n "$type_name" ]; then
      pass "$label: $topic produced a sample ($type_name)"
    else
      pass "$label: $topic produced a sample"
    fi
  else
    missing "$label: $topic exists but produced no sample within ${HZ_SECONDS}s"
  fi
}

optional_topic() {
  local topic="$1"
  local label="$2"
  if topic_exists "$topic"; then
    local type_name
    type_name="$(topic_type "$topic")"
    if [ -n "$type_name" ]; then
      pass "$label: $topic is live ($type_name)"
    else
      pass "$label: $topic is live"
    fi
  else
    warn "$label: $topic is not live"
  fi
}

sample_non_empty_detections() {
  local topic="$1"
  local label="$2"
  local sample
  sample="$(topic_sample "$topic")"
  if [ -z "$sample" ]; then
    missing "$label: no sample received from $topic within ${HZ_SECONDS}s"
    return
  fi
  if printf '%s\n' "$sample" | grep -q 'detections: \[\]'; then
    missing "$label: sample received but detections are empty"
  else
    pass "$label: sample contains at least one detection"
  fi
}

target_labels_value() {
  local config="$PROJECT_ROOT/configs/vision/maixcampro.yaml"
  if [ ! -f "$config" ]; then
    return 1
  fi
  awk -F: '
    /^[[:space:]]*target_labels[[:space:]]*:/ {
      sub(/^[^:]*:[[:space:]]*/, "", $0)
      gsub(/^[[:space:]]+|[[:space:]]+$/, "", $0)
      print $0
      found=1
      exit
    }
    END { if (!found) exit 1 }
  ' "$config"
}

has_saved_any_map() {
  find "$PROJECT_ROOT/maps" -maxdepth 1 -type f \( -name '*.yaml' -o -name '*.pgm' -o -name '*.png' \) 2>/dev/null | grep -q .
}

has_saved_real_map() {
  find "$PROJECT_ROOT/maps" -maxdepth 1 -type f \( -name '*.yaml' -o -name '*.pgm' -o -name '*.png' \) \
    ! -iname '*mock*' ! -iname '*bench*' 2>/dev/null | grep -q .
}

main() {
  printf '# RT Robot Completion Gate Audit\n\n'
  printf -- '- Generated: %s\n' "$(date -Is)"
  printf -- '- Project: %s\n' "$PROJECT_ROOT"
  printf -- '- MaixCAM IP: %s\n' "$MAIX_IP"
  printf -- '- Check window: %ss\n' "$HZ_SECONDS"

  section "Runtime Baseline"
  if have_command rostopic && have_command rosnode; then
    pass "ROS command line tools are available"
  else
    missing "ROS command line tools are not available"
  fi

  if timeout -k 1s "${ROS_QUERY_TIMEOUT_SECONDS}s" rosnode list >/dev/null 2>&1; then
    pass "ROS master is reachable"
  else
    missing "ROS master is not reachable"
  fi

  if [ -f "$PROJECT_ROOT/configs/vision/maixcampro.yaml" ]; then
    pass "vision config exists"
  else
    missing "vision config is missing"
  fi
  load_stm32_bridge_status
  if [ -n "$STM32_BRIDGE_MODE" ]; then
    info "STM32 bridge runtime: mode=${STM32_BRIDGE_MODE:-unknown} serial_ready=${STM32_BRIDGE_SERIAL_READY:-unknown} rx_line_count=${STM32_BRIDGE_RX_LINE_COUNT:-unknown} base_state_count=${STM32_BRIDGE_BASE_STATE_COUNT:-unknown}"
  fi

  section "Gate 1: LiDAR SLAM and Navigation"
  if [ -e /dev/wheeltec_lidar ]; then
    pass "N10P LiDAR alias exists at /dev/wheeltec_lidar"
    info "$(ls -l /dev/wheeltec_lidar 2>/dev/null)"
  else
    missing "N10P LiDAR alias /dev/wheeltec_lidar is missing"
  fi

  require_topic /scan "real LiDAR scan"
  optional_topic /map "SLAM map"
  optional_topic /nav/cmd_vel "navigation command output"

  if has_saved_real_map; then
    pass "a saved non-mock map file exists under maps/"
  elif has_saved_any_map; then
    warn "only bench/mock map files were found under maps/"
    missing "no saved real field map file exists under maps/"
  else
    missing "no saved real field map file exists under maps/"
  fi

  require_tf_transform base_link laser_link "base-to-laser"
  if stm32_bridge_is_mock_or_unproven; then
    if tf_transform_available odom base_link; then
      warn "odom-to-base TF exists, but it is from mock/unproven STM32 bridge mode=${STM32_BRIDGE_MODE:-unknown}"
    fi
    missing "real odom-to-base TF from STM32 is not proven"
  else
    require_tf_transform odom base_link "odom-to-base"
  fi

  missing "no live evidence recorded by this audit for a completed real navigation goal"

  section "Gate 2: MaixCAM Pro Vision Recognition and Reaction"
  if ip -br addr 2>/dev/null | grep -q '10\.103\.141\.100'; then
    pass "RK MaixCAM USB network address 10.103.141.100 is present"
  else
    missing "RK MaixCAM USB network address 10.103.141.100 is missing"
  fi

  if ping -c 1 -W 1 "$MAIX_IP" >/dev/null 2>&1; then
    pass "MaixCAM Pro responds at $MAIX_IP"
  else
    missing "MaixCAM Pro does not respond at $MAIX_IP"
  fi

  if ss -tnp 2>/dev/null | grep -q "ESTAB.*:9100"; then
    pass "RK bridge TCP port 9100 has an established MaixCAM connection"
  elif ss -ltnp 2>/dev/null | grep -q ':9100'; then
    warn "RK bridge TCP port 9100 is listening but no established connection was seen"
  else
    missing "RK bridge TCP port 9100 is not listening"
  fi

  require_topic /vision/detections "MaixCAM detection stream"
  require_topic_sample /vision/bridge_status "MaixCAM bridge status"
  require_topic /vision/target "selected vision target stream"

  local labels
  labels="$(target_labels_value || true)"
  if [ -n "$labels" ] && [ "$labels" != "[]" ] && [ "$labels" != '""' ] && [ "$labels" != "''" ]; then
    pass "competition target labels are configured: $labels"
  else
    missing "competition target labels are not configured in configs/vision/maixcampro.yaml"
  fi

  if topic_exists /vision/target; then
    sample_non_empty_detections /vision/target "real target detection"
  fi

  require_topic /vision/reaction_cmd_vel "vision reaction command"
  optional_topic /cmd_vel_mux/status "command mux status for vision priority"
  missing "no live evidence recorded by this audit for a documented robot reaction after target detection"

  section "Gate 3: RK3588 to STM32 Chassis Communication"
  local serial_devices=()
  local stm32_candidates=()
  mapfile -t serial_devices < <(rt_robot_all_serial_devices)
  mapfile -t stm32_candidates < <(rt_robot_stm32_serial_candidates)
  if [ "${#serial_devices[@]}" -gt 0 ]; then
    pass "serial devices found: ${serial_devices[*]}"
    for dev in "${serial_devices[@]}"; do
      info "$(ls -l "$dev" 2>/dev/null)"
      if rt_robot_is_lidar_serial "$dev"; then
        info "$dev resolves to LiDAR port $(rt_robot_lidar_port), so it is not counted as STM32"
      fi
    done
  else
    missing "no serial devices found"
  fi

  if [ "${#stm32_candidates[@]}" -gt 0 ]; then
    pass "STM32 candidate serial devices after excluding LiDAR: ${stm32_candidates[*]}"
  else
    missing "no STM32 candidate serial device found after excluding LiDAR port $(rt_robot_lidar_port)"
  fi

  if node_exists /stm32_serial_bridge; then
    pass "STM32 serial bridge node is running"
  else
    missing "STM32 serial bridge node is not running"
  fi

  optional_topic /stm32/bridge_status "STM32 bridge status"
  if [ -n "$STM32_BRIDGE_MODE" ]; then
    info "STM32 bridge classification: mode=${STM32_BRIDGE_MODE:-unknown} serial_ready=${STM32_BRIDGE_SERIAL_READY:-unknown} rx_line_count=${STM32_BRIDGE_RX_LINE_COUNT:-unknown} base_state_count=${STM32_BRIDGE_BASE_STATE_COUNT:-unknown}"
  fi
  if stm32_bridge_has_real_feedback; then
    require_topic_sample /base/state "STM32 base feedback"
    require_topic_sample /odom "STM32 odometry"
    require_tf_transform odom base_link "odom-to-base"
  else
    if topic_has_sample /base/state; then
      warn "STM32 base feedback topic has samples, but they are not accepted as real STM32 feedback"
    fi
    missing "real STM32 base feedback is not proven"
    if topic_has_sample /odom; then
      warn "STM32 odometry topic has samples, but they are not accepted as real STM32 odometry"
    fi
    missing "real STM32 odometry is not proven"
    if tf_transform_available odom base_link; then
      warn "odom-to-base TF exists, but it is not accepted as real STM32 TF"
    fi
    missing "real STM32 odom-to-base TF is not proven"
  fi
  optional_topic /cmd_vel "final chassis command topic"
  missing "no safe lifted/motors-disabled real command test evidence recorded by this audit"

  section "Gate 4: Full System Integration"
  local topic
  for topic in \
    /scan \
    /vision/detections \
    /vision/target \
    /vision/reaction_cmd_vel \
    /nav/cmd_vel \
    /cmd_vel_mux/status \
    /cmd_vel \
    /base/state \
    /odom \
    /tf \
    /map
  do
    case "$topic" in
      /base/state|/odom)
        if stm32_bridge_has_real_feedback; then
          require_topic_sample "$topic" "required integration topic"
        else
          if topic_has_sample "$topic"; then
            warn "required integration topic: $topic has a sample, but it is mock/unproven STM32 feedback"
          fi
          missing "required integration topic: $topic real STM32 sample is not proven"
        fi
        ;;
      *)
        require_topic "$topic" "required integration topic"
        ;;
    esac
  done
  require_tf_transform base_link laser_link "required integration base-to-laser"
  if stm32_bridge_has_real_feedback; then
    require_tf_transform odom base_link "required integration odom-to-base"
  else
    if tf_transform_available odom base_link; then
      warn "required integration odom-to-base TF exists, but it is mock/unproven"
    fi
    missing "required integration odom-to-base TF from real STM32 feedback is not proven"
  fi
  missing "no live evidence recorded by this audit for the full mapping, navigation, target detection, reaction, and chassis feedback demo"

  section "Observed Processes"
  ps -ef | grep -E 'roscore|rosmaster|roslaunch|lslidar|maixcampro|stm32|slam|gmapping|cartographer|move_base|amcl|cmd_vel_mux|vision_reaction|rviz' | grep -v grep || true

  section "Summary"
  printf -- '- PASS: %d\n' "$PASS_COUNT"
  printf -- '- WARN: %d\n' "$WARN_COUNT"
  printf -- '- MISSING: %d\n' "$MISSING_COUNT"
  if [ "$MISSING_COUNT" -eq 0 ]; then
    printf -- '- RESULT: COMPLETE\n'
  else
    printf -- '- RESULT: NOT COMPLETE\n'
  fi

  return "$FAIL"
}

if [ "$WRITE_RECORD" -eq 1 ]; then
  if [ -z "$RECORD_FILE" ]; then
    mkdir -p "$PROJECT_ROOT/docs/03_test_records"
    RECORD_FILE="$PROJECT_ROOT/docs/03_test_records/$(date +%Y-%m-%d_%H%M%S)_completion_gate_audit.md"
  fi
  set +e
  main > "$RECORD_FILE"
  STATUS=$?
  set -e
  cat "$RECORD_FILE"
  printf '\nrecord: %s\n' "$RECORD_FILE"
  exit "$STATUS"
fi

main
