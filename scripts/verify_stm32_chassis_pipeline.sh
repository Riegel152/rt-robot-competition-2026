#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
STM32_PORT="${STM32_PORT:-/dev/ttyCH341USB0}"
BAUDRATE="${BAUDRATE:-115200}"
BAUDS="${BAUDS:-115200 921600 460800 230400 57600 38400 9600 1500000}"
USB_WAIT_SECONDS="${USB_WAIT_SECONDS:-5}"
SAMPLE_SECONDS="${SAMPLE_SECONDS:-1}"
PASSIVE_SECONDS="${PASSIVE_SECONDS:-0.5}"
RESPONSE_SECONDS="${RESPONSE_SECONDS:-0.5}"
BRIDGE_SETTLE_SECONDS="${BRIDGE_SETTLE_SECONDS:-1}"
READINESS_SAMPLE_SECONDS="${READINESS_SAMPLE_SECONDS:-1}"
SAFE_COMMAND_TOPIC="${SAFE_COMMAND_TOPIC:-/rt_robot_verify_unused_cmd_vel}"
RUN_LOOPBACK=0
RUN_PROTOCOL=1
RUN_BRIDGE=1
RUN_SLAM_CHECK=1
TRY_START_RTTHREAD_TASK=0
WRITE_RECORD="${WRITE_RECORD:-1}"
RECORD_FILE=""

usage() {
  cat <<'EOF'
Usage: ./scripts/verify_stm32_chassis_pipeline.sh [options]

RK-side safe verifier for the STM32 chassis feedback path.

Safety:
  - Refuses to treat the known LiDAR serial port as STM32.
  - Sends only RT-Thread shell/status queries and enable:false zero cmd_vel.
  - Uses an unused command topic by default: /rt_robot_verify_unused_cmd_vel.
  - Does not publish nonzero motion commands and does not enable cmd_vel_mux.

Options:
  --quick              Use short field-debug windows.
  --loopback           Run USB-UART TX/RX loopback. Hardware must be changed:
                       disconnect STM32 TX/RX and short USB-UART TX to RX.
  --loopback-only      Run only the loopback isolation step.
  --no-protocol        Skip passive/safe serial protocol probe.
  --no-bridge          Skip RK bridge feedback verification.
  --no-slam-check      Skip SLAM readiness check after chassis verification.
  --try-start-task     Also send RT-Thread rt_robot_chassis_task_start during
                       protocol probe. Use only when motors are disabled.
  --write-record       Save output under docs/03_test_records.
  --no-record          Do not save a record.
  --record-file=PATH   Save output to a specific path.
EOF
}

for arg in "$@"; do
  case "$arg" in
    --quick)
      USB_WAIT_SECONDS=3
      SAMPLE_SECONDS=1
      PASSIVE_SECONDS=0.2
      RESPONSE_SECONDS=0.2
      BRIDGE_SETTLE_SECONDS=1
      READINESS_SAMPLE_SECONDS=1
      ;;
    --loopback)
      RUN_LOOPBACK=1
      ;;
    --loopback-only)
      RUN_LOOPBACK=1
      RUN_PROTOCOL=0
      RUN_BRIDGE=0
      RUN_SLAM_CHECK=0
      ;;
    --no-protocol)
      RUN_PROTOCOL=0
      ;;
    --no-bridge)
      RUN_BRIDGE=0
      ;;
    --no-slam-check)
      RUN_SLAM_CHECK=0
      ;;
    --try-start-task)
      TRY_START_RTTHREAD_TASK=1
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
    RECORD_FILE="$PROJECT_ROOT/docs/03_test_records/$(date +%Y-%m-%d_%H%M%S)_stm32_chassis_pipeline.md"
  fi
  exec > >(tee "$RECORD_FILE") 2>&1
fi

FAIL=0
DIAG_FILE=""

section() {
  printf '\n== %s ==\n' "$1"
}

run_step() {
  local name="$1"
  shift

  section "$name"
  printf 'command:'
  printf ' %q' "$@"
  printf '\n'
  set +e
  "$@"
  local status=$?
  set -e
  if [ "$status" -eq 0 ]; then
    echo "STEP_RESULT=PASS name=$name"
  else
    echo "STEP_RESULT=FAIL status=$status name=$name"
    FAIL=1
  fi
  return "$status"
}

echo "# STM32 Chassis Pipeline Verification"
echo
echo "- Generated: $(date -Is)"
echo "- Project: $PROJECT_ROOT"
echo "- STM32_PORT: $STM32_PORT"
echo "- BAUDRATE: $BAUDRATE"
echo "- BAUDS: $BAUDS"
echo "- USB_WAIT_SECONDS: $USB_WAIT_SECONDS"
echo "- SAMPLE_SECONDS: $SAMPLE_SECONDS"
echo "- SAFE_COMMAND_TOPIC: $SAFE_COMMAND_TOPIC"
echo "- RUN_LOOPBACK=$RUN_LOOPBACK RUN_PROTOCOL=$RUN_PROTOCOL RUN_BRIDGE=$RUN_BRIDGE RUN_SLAM_CHECK=$RUN_SLAM_CHECK TRY_START_RTTHREAD_TASK=$TRY_START_RTTHREAD_TASK"
echo
echo "Safety: no nonzero motion command is published by this script."

run_step "Wait for STM32 USB-UART" env \
  TIMEOUT_SECONDS="$USB_WAIT_SECONDS" \
  RUN_READINESS=0 \
  "$PROJECT_ROOT/scripts/wait_for_stm32_usb.sh" || true

section "Port Role"
if [ ! -e "$STM32_PORT" ]; then
  echo "PORT_STATUS=missing port=$STM32_PORT"
  FAIL=1
elif rt_robot_is_lidar_serial "$STM32_PORT"; then
  echo "PORT_STATUS=wrong_role port=$STM32_PORT role=lidar"
  FAIL=1
else
  echo "PORT_STATUS=ok port=$STM32_PORT role=stm32_candidate_or_unknown"
  ls -l "$STM32_PORT" || true
  udevadm info --query=property --name="$STM32_PORT" 2>/dev/null | \
    grep -E 'DEVNAME=|ID_VENDOR=|ID_MODEL=|ID_SERIAL=|ID_USB_DRIVER=|DEVLINKS=' || true
fi

DIAG_FILE="$PROJECT_ROOT/docs/03_test_records/$(date +%Y-%m-%d_%H%M%S)_stm32_serial_path_diagnosis.md"
diag_args=(--write-record "--record-file=$DIAG_FILE")
if [ "$RUN_LOOPBACK" = "1" ]; then
  diag_args+=(--loopback)
fi
if [ "$RUN_PROTOCOL" != "1" ]; then
  diag_args+=(--no-protocol)
fi
if [ "$RUN_BRIDGE" != "1" ]; then
  diag_args+=(--no-bridge)
fi
if [ "$TRY_START_RTTHREAD_TASK" = "1" ]; then
  diag_args+=(--try-start-task)
fi

run_step "Serial path diagnosis" env \
  STM32_PORT="$STM32_PORT" \
  BAUDRATE="$BAUDRATE" \
  BAUDS="$BAUDS" \
  SAMPLE_SECONDS="$SAMPLE_SECONDS" \
  PASSIVE_SECONDS="$PASSIVE_SECONDS" \
  RESPONSE_SECONDS="$RESPONSE_SECONDS" \
  BRIDGE_SETTLE_SECONDS="$BRIDGE_SETTLE_SECONDS" \
  READINESS_SAMPLE_SECONDS="$READINESS_SAMPLE_SECONDS" \
  SAFE_COMMAND_TOPIC="$SAFE_COMMAND_TOPIC" \
  "$PROJECT_ROOT/scripts/diagnose_stm32_serial_path.sh" \
  "${diag_args[@]}" || true

section "Diagnosis Summary"
if [ -f "$DIAG_FILE" ]; then
  grep -E 'loopback_status=|protocol_bytes=|bridge_base_state=|bridge_odom=|CONCLUSION:|STM32_SERIAL_PATH_DIAG_' "$DIAG_FILE" || true
else
  echo "diagnosis_record=missing"
fi

if [ "$RUN_SLAM_CHECK" = "1" ]; then
  if [ -f "$DIAG_FILE" ] && grep -q 'bridge_base_state=sample' "$DIAG_FILE" && grep -q 'bridge_odom=sample' "$DIAG_FILE"; then
    run_step "SLAM readiness after STM32 feedback" env \
      SAMPLE_SECONDS="$SAMPLE_SECONDS" \
      "$PROJECT_ROOT/scripts/check_slam_readiness.sh" || true
  else
    section "SLAM readiness skipped"
    echo "reason=STM32 feedback is not live yet"
  fi
else
  section "SLAM readiness skipped"
  echo "reason=disabled"
fi

section "Next Commands"
if [ "$RUN_LOOPBACK" != "1" ]; then
  cat <<EOF
If STM32 still sends no bytes, isolate the USB-UART adapter:

  1. Disconnect USB-UART TX/RX from STM32 UART pins.
  2. Short USB-UART TX to RX.
  3. Do not short VCC.
  4. Run:

     ./scripts/verify_stm32_chassis_pipeline.sh --loopback-only --write-record
EOF
else
  cat <<EOF
After loopback:
  - If LOOPBACK_OK, reconnect STM32 and focus on UART pins, TX/RX crossover,
    common ground, baud rate, and the RT-Thread chassis task.
  - If LOOPBACK_FAIL, recheck the adapter, cable, selected port, and TX/RX short.
EOF
fi

cat <<EOF

After STM32 firmware starts publishing base_state:

  STM32_PORT=$STM32_PORT ./scripts/verify_stm32_chassis_pipeline.sh --quick --write-record

Only after /base/state, /odom, and odom -> base_link are live should real motion
or cmd_vel_mux be enabled.
EOF

section "Summary"
if [ -f "$DIAG_FILE" ] && grep -q 'bridge_base_state=sample' "$DIAG_FILE" && grep -q 'bridge_odom=sample' "$DIAG_FILE"; then
  echo "STM32_CHASSIS_PIPELINE_OK"
else
  echo "STM32_CHASSIS_PIPELINE_NOT_READY"
  FAIL=1
fi
if [ "$WRITE_RECORD" = "1" ]; then
  echo "record: $RECORD_FILE"
fi

exit "$FAIL"
