#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
STM32_PORT="${STM32_PORT:-/dev/ttyCH341USB0}"
SERVO_IDS="${SERVO_IDS:-1}"
SAMPLE_SECONDS="${SAMPLE_SECONDS:-1}"
REQUIRE_ROS="${REQUIRE_ROS:-1}"
WRITE_RECORD="${WRITE_RECORD:-1}"
RECORD_FILE=""

usage() {
  cat <<'EOF'
Usage: ./scripts/verify_hiwonder_safe_bringup.sh [options]

Safe checker for the RK3588 -> STM32 -> Hiwonder bus servo controller bring-up.

This script does not send servo motion commands. It checks:
  - C protocol frame helpers for the Hiwonder controller
  - STM32 serial-port role
  - ROS STM32 feedback topics when roscore is running

Options:
  --quick              Use short sampling windows.
  --servo-ids=LIST     Expected first bring-up servo IDs, comma-separated.
  --no-ros             Do not require live ROS /base/state, /odom, and TF.
  --write-record       Save output under docs/03_test_records.
  --no-record          Do not save a record.
  --record-file=PATH   Save output to a specific path.
EOF
}

for arg in "$@"; do
  case "$arg" in
    --quick)
      SAMPLE_SECONDS=1
      ;;
    --servo-ids=*)
      SERVO_IDS="${arg#*=}"
      ;;
    --no-ros)
      REQUIRE_ROS=0
      ;;
    --write-record)
      WRITE_RECORD=1
      ;;
    --no-record)
      WRITE_RECORD=0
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

if [ "$WRITE_RECORD" = "1" ]; then
  if [ -z "$RECORD_FILE" ]; then
    mkdir -p "$PROJECT_ROOT/docs/03_test_records"
    RECORD_FILE="$PROJECT_ROOT/docs/03_test_records/$(date +%Y-%m-%d_%H%M%S)_hiwonder_safe_bringup.md"
  fi
  exec > >(tee "$RECORD_FILE") 2>&1
fi

FAIL=0

section() {
  printf '\n== %s ==\n' "$1"
}

pass() {
  echo "[PASS] $*"
}

warn() {
  echo "[WARN] $*"
}

missing() {
  echo "[MISSING] $*"
  FAIL=1
}

topic_has_sample() {
  local topic="$1"
  timeout "$SAMPLE_SECONDS" rostopic echo -n 1 "$topic" >/tmp/rt_robot_topic_sample.$$ 2>/dev/null
}

status_json_field() {
  local field="$1"
  local raw
  raw="$(timeout "$SAMPLE_SECONDS" rostopic echo -n 1 /stm32/bridge_status 2>/dev/null || true)"
  printf '%s\n' "$raw" | python3 -c '
import json
import sys

field = sys.argv[1]
data_line = ""
for line in sys.stdin:
    line = line.strip()
    if line.startswith("data:"):
        data_line = line.split(":", 1)[1].strip()
        break
if not data_line:
    sys.exit(1)
try:
    payload = json.loads(json.loads(data_line) if data_line.startswith(chr(34)) else data_line)
except Exception:
    sys.exit(1)
value = payload.get(field)
if isinstance(value, bool):
    print("true" if value else "false")
elif value is not None:
    print(value)
' "$field"
}

echo "# Hiwonder Bus Servo Safe Bring-Up Verification"
echo
echo "- Generated: $(date -Is)"
echo "- Project: $PROJECT_ROOT"
echo "- STM32_PORT: $STM32_PORT"
echo "- SERVO_IDS: $SERVO_IDS"
echo "- SAMPLE_SECONDS: $SAMPLE_SECONDS"
echo "- REQUIRE_ROS: $REQUIRE_ROS"
echo
echo "Safety: this checker does not send servo motion commands."

section "Protocol helper smoke"
if bash "$PROJECT_ROOT/scripts/smoke_hiwonder_bus_servo_controller_c.sh"; then
  pass "Hiwonder frame builder/parser smoke test passed"
else
  missing "Hiwonder frame builder/parser smoke test failed"
fi

section "Hardware checklist"
echo "- Servo controller main power is on the blue screw terminal, not the TTL header 5V pin."
echo "- LX-224HV supply must match the servo controller and servo rating."
echo "- STM32 TX crosses to controller RX, STM32 RX crosses to controller TX."
echo "- STM32 GND and controller GND are common."
echo "- First bring-up uses only servo ID(s): $SERVO_IDS."
echo "- First live commands should be controller voltage read, multi-servo unload, and position read."

section "STM32 serial role"
if [ ! -e "$STM32_PORT" ]; then
  missing "STM32 port is missing: $STM32_PORT"
elif rt_robot_is_lidar_serial "$STM32_PORT"; then
  missing "configured STM32 port resolves to LiDAR, not STM32: $STM32_PORT"
else
  pass "configured STM32 port exists and is not the known LiDAR port: $STM32_PORT"
  ls -l "$STM32_PORT" || true
fi

section "ROS STM32 feedback"
if ! command -v rostopic >/dev/null 2>&1 || ! rostopic list >/tmp/rt_robot_rostopic_list.$$ 2>/dev/null; then
  if [ "$REQUIRE_ROS" = "1" ]; then
    missing "ROS master is not reachable; live /base/state and /odom checks are required"
  else
    warn "ROS master is not reachable; skip live /base/state and /odom checks"
  fi
else
  pass "ROS master is reachable"

  serial_ready="$(status_json_field serial_ready || true)"
  rx_line_count="$(status_json_field rx_line_count || true)"
  base_state_count="$(status_json_field base_state_count || true)"
  if [ "$serial_ready" = "true" ]; then
    pass "/stm32/bridge_status serial_ready=true"
  else
    missing "/stm32/bridge_status serial_ready is not true"
  fi
  if [ "${rx_line_count:-0}" -gt 0 ] 2>/dev/null; then
    pass "/stm32/bridge_status rx_line_count=$rx_line_count"
  else
    missing "/stm32/bridge_status rx_line_count is not increasing"
  fi
  if [ "${base_state_count:-0}" -gt 0 ] 2>/dev/null; then
    pass "/stm32/bridge_status base_state_count=$base_state_count"
  else
    missing "/stm32/bridge_status base_state_count is not increasing"
  fi

  if topic_has_sample /base/state; then
    pass "/base/state produced a sample"
  else
    missing "/base/state produced no sample"
  fi
  if topic_has_sample /odom; then
    pass "/odom produced a sample"
  else
    missing "/odom produced no sample"
  fi
  if timeout "$SAMPLE_SECONDS" rosrun tf tf_echo odom base_link >/tmp/rt_robot_tf_sample.$$ 2>/dev/null; then
    pass "odom -> base_link TF is available"
  else
    missing "odom -> base_link TF is missing"
  fi
fi

section "Next safe hardware steps"
cat <<EOF
1. Keep the servo unloaded or mechanically safe.
2. Power the Hiwonder controller from the blue screw terminal and switch it ON.
3. On STM32, start with 9600 baud on the controller UART.
4. Send only these first controller frames from STM32:
   - GET_BATTERY_VOLTAGE
   - MULT_SERVO_UNLOAD for ID(s): $SERVO_IDS
   - MULT_SERVO_POS_READ for ID(s): $SERVO_IDS
5. Only after stable readback should a separate small-angle motion test be added.
EOF

section "Summary"
if [ "$FAIL" -eq 0 ]; then
  echo "HIWONDER_SAFE_BRINGUP_OK"
else
  echo "HIWONDER_SAFE_BRINGUP_NOT_READY"
fi
if [ "$WRITE_RECORD" = "1" ]; then
  echo "record: $RECORD_FILE"
fi

rm -f /tmp/rt_robot_topic_sample.$$ /tmp/rt_robot_rostopic_list.$$ /tmp/rt_robot_tf_sample.$$ 2>/dev/null || true
exit "$FAIL"
