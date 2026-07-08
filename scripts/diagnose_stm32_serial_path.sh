#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
STM32_PORT="${STM32_PORT:-/dev/ttyCH341USB0}"
BAUDRATE="${BAUDRATE:-115200}"
BAUDS="${BAUDS:-115200 921600 460800 230400 57600 38400 9600 1500000}"
SAMPLE_SECONDS="${SAMPLE_SECONDS:-1}"
PASSIVE_SECONDS="${PASSIVE_SECONDS:-0.5}"
RESPONSE_SECONDS="${RESPONSE_SECONDS:-0.5}"
BRIDGE_SETTLE_SECONDS="${BRIDGE_SETTLE_SECONDS:-1}"
READINESS_SAMPLE_SECONDS="${READINESS_SAMPLE_SECONDS:-1}"
SAFE_COMMAND_TOPIC="${SAFE_COMMAND_TOPIC:-/rt_robot_verify_unused_cmd_vel}"
RUN_LOOPBACK=0
RUN_PROTOCOL=1
RUN_BRIDGE=1
TRY_START_RTTHREAD_TASK=0
WRITE_RECORD=0
RECORD_FILE=""

usage() {
  cat <<'EOF'
Usage: ./scripts/diagnose_stm32_serial_path.sh [options]

One-entry STM32 serial-path diagnosis. It is safe by default:
  - refuses to use the known LiDAR port as STM32
  - sends only RT-Thread shell/status queries and enable:false zero cmd_vel
  - uses an unused command topic for RK bridge verification
  - publishes no nonzero motion command

Options:
  --loopback              Run USB-UART TX/RX loopback test.
                          Hardware must be changed first: disconnect STM32
                          UART TX/RX and temporarily short USB-UART TX to RX.
  --no-protocol           Skip multi-baud passive/response serial probe.
  --no-bridge             Skip RK stm32_serial_bridge verification.
  --try-start-task        Also send RT-Thread rt_robot_chassis_task_start during
                          protocol probe. Use only after confirming this is safe
                          for your STM32 firmware state.
  --write-record          Save output under docs/03_test_records.
  --record-file=PATH      Save output to a specific path.
EOF
}

for arg in "$@"; do
  case "$arg" in
    --loopback)
      RUN_LOOPBACK=1
      ;;
    --no-protocol)
      RUN_PROTOCOL=0
      ;;
    --no-bridge)
      RUN_BRIDGE=0
      ;;
    --try-start-task)
      TRY_START_RTTHREAD_TASK=1
      ;;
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

if [ "$WRITE_RECORD" = "1" ]; then
  if [ -z "$RECORD_FILE" ]; then
    mkdir -p "$PROJECT_ROOT/docs/03_test_records"
    RECORD_FILE="$PROJECT_ROOT/docs/03_test_records/$(date +%Y-%m-%d_%H%M%S)_stm32_serial_path_diagnosis.md"
  fi
  exec > >(tee "$RECORD_FILE") 2>&1
fi

FAIL=0
LOOPBACK_STATUS="not_run"
PROTOCOL_BYTES="unknown"
BRIDGE_BASE_STATE="unknown"
BRIDGE_ODOM="unknown"

section() {
  printf '\n## %s\n' "$1"
}

run_capture_step() {
  local name="$1"
  local output_file="$2"
  shift 2
  section "$name"
  printf 'command:'
  printf ' %q' "$@"
  printf '\n'
  set +e
  "$@" 2>&1 | tee "$output_file"
  local status=${PIPESTATUS[0]}
  set -e
  echo "STEP_EXIT_CODE=$status"
  if [ "$status" -ne 0 ]; then
    FAIL=1
  fi
  return 0
}

print_serial_identity() {
  local port="$1"
  if [ -e "$port" ]; then
    ls -l "$port" || true
    udevadm info --query=property --name="$port" 2>/dev/null | \
      grep -E 'DEVNAME=|ID_VENDOR=|ID_MODEL=|ID_SERIAL=|ID_USB_DRIVER=|DEVLINKS=' || true
  else
    echo "missing: $port"
  fi
}

echo "# STM32 Serial Path Diagnosis"
echo
echo "- Generated: $(date -Is)"
echo "- Project: $PROJECT_ROOT"
echo "- STM32_PORT: $STM32_PORT"
echo "- BAUDRATE: $BAUDRATE"
echo "- BAUDS: $BAUDS"
echo "- RUN_LOOPBACK=$RUN_LOOPBACK RUN_PROTOCOL=$RUN_PROTOCOL RUN_BRIDGE=$RUN_BRIDGE TRY_START_RTTHREAD_TASK=$TRY_START_RTTHREAD_TASK"
echo
echo "Safety: this diagnosis publishes no nonzero motion command."

section "Serial Device Inventory"
echo "Known LiDAR alias:"
ls -l /dev/wheeltec_lidar 2>/dev/null || echo "/dev/wheeltec_lidar missing"
echo
echo "Candidate STM32 serial devices after excluding LiDAR:"
mapfile -t stm32_candidates < <(rt_robot_stm32_serial_candidates)
if [ "${#stm32_candidates[@]}" -gt 0 ]; then
  printf '  %s\n' "${stm32_candidates[@]}"
else
  echo "  none"
  FAIL=1
fi
echo
echo "Configured STM32 port:"
print_serial_identity "$STM32_PORT"

if [ ! -e "$STM32_PORT" ]; then
  echo "DIAG_FAIL missing STM32_PORT=$STM32_PORT"
  FAIL=1
elif rt_robot_is_lidar_serial "$STM32_PORT"; then
  echo "DIAG_FAIL STM32_PORT resolves to LiDAR, not STM32: $STM32_PORT"
  FAIL=1
else
  echo "PORT_ROLE_OK configured port is not the LiDAR: $STM32_PORT"
fi

tmp_dir="$(mktemp -d)"
cleanup() {
  rm -rf "$tmp_dir"
}
trap cleanup EXIT

if [ "$RUN_LOOPBACK" = "1" ]; then
  section "USB-UART Loopback Test"
  cat <<EOF
Hardware setup required before this step:
  1. Disconnect USB-UART TX/RX from STM32 UART pins.
  2. Temporarily short USB-UART TX to USB-UART RX.
  3. Do not short VCC.

Expected result with correct short: LOOPBACK_OK
EOF
  run_capture_step "Loopback execution" "$tmp_dir/loopback.txt" env \
    PORT="$STM32_PORT" \
    BAUDRATE="$BAUDRATE" \
    TIMEOUT_SECONDS="$SAMPLE_SECONDS" \
    "$PROJECT_ROOT/scripts/test_stm32_usb_uart_loopback.sh"
  if grep -q 'LOOPBACK_OK' "$tmp_dir/loopback.txt"; then
    LOOPBACK_STATUS="ok"
  elif grep -q 'LOOPBACK_FAIL' "$tmp_dir/loopback.txt"; then
    LOOPBACK_STATUS="fail"
  else
    LOOPBACK_STATUS="unknown"
  fi
else
  section "USB-UART Loopback Test Skipped"
  echo "Run with --loopback after physically shorting USB-UART TX/RX."
fi

if [ "$RUN_PROTOCOL" = "1" ]; then
  run_capture_step "Safe Multi-Baud STM32 Probe" "$tmp_dir/protocol.txt" env \
    PORT="$STM32_PORT" \
    BAUDS="$BAUDS" \
    PASSIVE_SECONDS="$PASSIVE_SECONDS" \
    RESPONSE_SECONDS="$RESPONSE_SECONDS" \
    TRY_START_RTTHREAD_TASK="$TRY_START_RTTHREAD_TASK" \
    "$PROJECT_ROOT/scripts/probe_stm32_serial.sh"
  if grep -Eq '(passive_bytes|response_bytes)=[1-9][0-9]*' "$tmp_dir/protocol.txt"; then
    PROTOCOL_BYTES="seen"
  else
    PROTOCOL_BYTES="none"
  fi
else
  section "Safe Multi-Baud STM32 Probe Skipped"
fi

if [ "$RUN_BRIDGE" = "1" ]; then
  run_capture_step "RK Bridge Feedback Verification" "$tmp_dir/bridge.txt" env \
    STM32_PORT="$STM32_PORT" \
    BAUDRATE="$BAUDRATE" \
    SAMPLE_SECONDS="$SAMPLE_SECONDS" \
    BRIDGE_SETTLE_SECONDS="$BRIDGE_SETTLE_SECONDS" \
    READINESS_SAMPLE_SECONDS="$READINESS_SAMPLE_SECONDS" \
    COMMAND_TOPIC="$SAFE_COMMAND_TOPIC" \
    KEEP_BRIDGE_RUNNING=0 \
    "$PROJECT_ROOT/scripts/verify_stm32_after_flash.sh"
  if grep -q 'base state.*produced a sample\|/base/state produced a sample\|BASE_STATE' "$tmp_dir/bridge.txt"; then
    BRIDGE_BASE_STATE="sample"
  elif grep -q 'base state topic exists but no sample\|/base/state is missing\|base state.*missing' "$tmp_dir/bridge.txt"; then
    BRIDGE_BASE_STATE="none"
  fi
  if grep -q 'odometry.*produced a sample\|/odom produced a sample\|ODOM_SAMPLE_OK' "$tmp_dir/bridge.txt"; then
    BRIDGE_ODOM="sample"
  elif grep -q 'odometry topic exists but no sample\|/odom is missing\|odometry.*missing' "$tmp_dir/bridge.txt"; then
    BRIDGE_ODOM="none"
  fi
else
  section "RK Bridge Feedback Verification Skipped"
fi

section "Interpretation"
echo "loopback_status=$LOOPBACK_STATUS"
echo "protocol_bytes=$PROTOCOL_BYTES"
echo "bridge_base_state=$BRIDGE_BASE_STATE"
echo "bridge_odom=$BRIDGE_ODOM"
echo
if [ "$LOOPBACK_STATUS" = "fail" ]; then
  echo "CONCLUSION: USB-UART adapter/cable/TX-RX short path is not proven. Recheck the short, cable, adapter, and selected port before blaming STM32 firmware."
elif [ "$LOOPBACK_STATUS" = "ok" ] && [ "$PROTOCOL_BYTES" = "none" ]; then
  echo "CONCLUSION: USB-UART adapter path works, but STM32 sends no protocol/shell bytes. Focus on STM32 UART pins, TX/RX crossover, common ground, baud rate, and RT-Thread chassis task startup."
elif [ "$PROTOCOL_BYTES" = "seen" ] && { [ "$BRIDGE_BASE_STATE" = "none" ] || [ "$BRIDGE_ODOM" = "none" ]; }; then
  echo "CONCLUSION: Some serial bytes are present, but RK bridge still cannot parse base_state/odom. Check STM32 message format against the RK protocol."
elif [ "$BRIDGE_BASE_STATE" = "sample" ] && [ "$BRIDGE_ODOM" = "sample" ]; then
  echo "CONCLUSION: STM32 feedback path is live. Next: run ./scripts/check_slam_readiness.sh and continue SLAM bring-up."
else
  echo "CONCLUSION: Diagnosis needs the next hardware action. For adapter isolation, run --loopback after shorting USB-UART TX/RX."
fi

section "Next Commands"
echo "Adapter/cable isolation after TX/RX short:"
echo "  PORT=$STM32_PORT ./scripts/diagnose_stm32_serial_path.sh --loopback --no-protocol --no-bridge --write-record"
echo "After reconnecting STM32 and starting/flashing the RT-Thread protocol task:"
echo "  STM32_PORT=$STM32_PORT ./scripts/diagnose_stm32_serial_path.sh --write-record"
echo "Combined post-action check:"
echo "  ./scripts/verify_after_hardware_actions.sh --quick --write-record"

if [ "$WRITE_RECORD" = "1" ]; then
  echo
  echo "record: $RECORD_FILE"
fi

if [ "$FAIL" -eq 0 ]; then
  echo "STM32_SERIAL_PATH_DIAG_OK"
else
  echo "STM32_SERIAL_PATH_DIAG_NOT_READY"
fi

exit "$FAIL"
