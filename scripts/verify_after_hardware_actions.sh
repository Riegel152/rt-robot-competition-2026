#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
STM32_PORT="${STM32_PORT:-/dev/ttyCH341USB0}"
BAUDRATE="${BAUDRATE:-115200}"
STM32_WAIT_SECONDS="${STM32_WAIT_SECONDS:-10}"
MAIX_WAIT_SECONDS="${MAIX_WAIT_SECONDS:-10}"
SAMPLE_SECONDS="${SAMPLE_SECONDS:-3}"
SAFE_COMMAND_TOPIC="${SAFE_COMMAND_TOPIC:-/rt_robot_verify_unused_cmd_vel}"
BRIDGE_SETTLE_SECONDS="${BRIDGE_SETTLE_SECONDS:-4}"
READINESS_SAMPLE_SECONDS="${READINESS_SAMPLE_SECONDS:-2}"
RUN_STM32="${RUN_STM32:-1}"
RUN_MAIX="${RUN_MAIX:-1}"
RUN_SLAM="${RUN_SLAM:-1}"
RUN_STATUS="${RUN_STATUS:-1}"
RUN_AUDIT="${RUN_AUDIT:-1}"
STEP_TIMEOUT_SECONDS="${STEP_TIMEOUT_SECONDS:-}"
QUICK_MODE=0
WRITE_RECORD="${WRITE_RECORD:-1}"
RECORD_FILE=""

usage() {
  cat <<'EOF'
Usage: ./scripts/verify_after_hardware_actions.sh [--quick] [--write-record] [--no-record] [--record-file=PATH]

Safe post-action verifier for the current three-part integration goal. Run this
after starting/flashing the STM32 protocol task and/or starting the MaixCAM Pro
client.

Safety:
  - Does not publish nonzero motion commands.
  - Starts the STM32 bridge using an unused command topic by default:
    /rt_robot_verify_unused_cmd_vel
  - Keeps the STM32 bridge running only if real base_state/odom verification
    succeeds; otherwise it stops it.

Environment flags:
  RUN_STM32=0       skip STM32 verification
  RUN_MAIX=0        skip MaixCAM client wait
  RUN_SLAM=0        skip SLAM readiness check
  RUN_STATUS=0      skip three-part status record
  RUN_AUDIT=0       skip strict completion audit
  STEP_TIMEOUT_SECONDS=N
                    cap each child verification step at N seconds

Options:
  --quick            Use short field-debug windows and skip strict audit.
EOF
}

for arg in "$@"; do
  case "$arg" in
    --quick)
      QUICK_MODE=1
      STM32_WAIT_SECONDS=3
      MAIX_WAIT_SECONDS=3
      SAMPLE_SECONDS=1
      BRIDGE_SETTLE_SECONDS=1
      READINESS_SAMPLE_SECONDS=1
      RUN_AUDIT=0
      if [ -z "$STEP_TIMEOUT_SECONDS" ]; then
        STEP_TIMEOUT_SECONDS=25
      fi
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

if [ -z "$STEP_TIMEOUT_SECONDS" ]; then
  STEP_TIMEOUT_SECONDS=120
fi

cd "$PROJECT_ROOT"
set +u
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null 2>&1 || true
set -u

if [ "$WRITE_RECORD" = "1" ]; then
  if [ -z "$RECORD_FILE" ]; then
    mkdir -p "$PROJECT_ROOT/docs/03_test_records"
    RECORD_FILE="$PROJECT_ROOT/docs/03_test_records/$(date +%Y-%m-%d_%H%M%S)_post_hardware_verify.md"
  fi
  exec > >(tee "$RECORD_FILE") 2>&1
fi

FAIL=0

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
  if [ "$STEP_TIMEOUT_SECONDS" -gt 0 ] && command -v timeout >/dev/null 2>&1; then
    timeout -k 5s "${STEP_TIMEOUT_SECONDS}s" "$@"
  else
    "$@"
  fi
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

stop_stm32_bridge() {
  rosnode kill /stm32_serial_bridge >/dev/null 2>&1 || true
  pkill -f 'roslaunch rt_robot_stm32_bridge stm32_bridge.launch' >/dev/null 2>&1 || true
  pkill -f 'stm32_serial_bridge.py' >/dev/null 2>&1 || true
}

printf '# RT Robot Post-Hardware Verification\n\n'
printf -- '- Generated: %s\n' "$(date -Is)"
printf -- '- Project: %s\n' "$PROJECT_ROOT"
printf -- '- STM32_PORT: %s\n' "$STM32_PORT"
printf -- '- BAUDRATE: %s\n' "$BAUDRATE"
printf -- '- SAMPLE_SECONDS: %s\n' "$SAMPLE_SECONDS"
printf -- '- BRIDGE_SETTLE_SECONDS: %s\n' "$BRIDGE_SETTLE_SECONDS"
printf -- '- READINESS_SAMPLE_SECONDS: %s\n' "$READINESS_SAMPLE_SECONDS"
printf -- '- SAFE_COMMAND_TOPIC: %s\n' "$SAFE_COMMAND_TOPIC"
printf -- '- STEP_TIMEOUT_SECONDS: %s\n' "$STEP_TIMEOUT_SECONDS"
printf -- '- RUN_STM32=%s RUN_MAIX=%s RUN_SLAM=%s RUN_STATUS=%s RUN_AUDIT=%s QUICK_MODE=%s\n' \
  "$RUN_STM32" "$RUN_MAIX" "$RUN_SLAM" "$RUN_STATUS" "$RUN_AUDIT" "$QUICK_MODE"

if [ "$RUN_STM32" = "1" ]; then
  run_step "STM32 USB wait" env \
    TIMEOUT_SECONDS="$STM32_WAIT_SECONDS" \
    RUN_READINESS=0 \
    "$PROJECT_ROOT/scripts/wait_for_stm32_usb.sh" || true

  section "STM32 protocol verification"
  set +e
  if [ "$STEP_TIMEOUT_SECONDS" -gt 0 ] && command -v timeout >/dev/null 2>&1; then
    timeout -k 5s "${STEP_TIMEOUT_SECONDS}s" env \
      STM32_PORT="$STM32_PORT" \
      BAUDRATE="$BAUDRATE" \
      SAMPLE_SECONDS="$SAMPLE_SECONDS" \
      BRIDGE_SETTLE_SECONDS="$BRIDGE_SETTLE_SECONDS" \
      READINESS_SAMPLE_SECONDS="$READINESS_SAMPLE_SECONDS" \
      COMMAND_TOPIC="$SAFE_COMMAND_TOPIC" \
      KEEP_BRIDGE_RUNNING=1 \
      "$PROJECT_ROOT/scripts/verify_stm32_after_flash.sh"
  else
    env \
      STM32_PORT="$STM32_PORT" \
      BAUDRATE="$BAUDRATE" \
      SAMPLE_SECONDS="$SAMPLE_SECONDS" \
      BRIDGE_SETTLE_SECONDS="$BRIDGE_SETTLE_SECONDS" \
      READINESS_SAMPLE_SECONDS="$READINESS_SAMPLE_SECONDS" \
      COMMAND_TOPIC="$SAFE_COMMAND_TOPIC" \
      KEEP_BRIDGE_RUNNING=1 \
      "$PROJECT_ROOT/scripts/verify_stm32_after_flash.sh"
  fi
  stm32_status=$?
  set -e
  if [ "$stm32_status" -eq 0 ]; then
    echo "STEP_RESULT=PASS name=STM32 protocol verification"
    echo "STM32 bridge kept running with safe command topic: $SAFE_COMMAND_TOPIC"
  else
    echo "STEP_RESULT=FAIL status=$stm32_status name=STM32 protocol verification"
    echo "Stopping STM32 bridge because verification did not pass."
    stop_stm32_bridge
    FAIL=1
  fi
else
  section "STM32 verification skipped"
fi

if [ "$RUN_MAIX" = "1" ]; then
  run_step "MaixCAM client wait" env \
    TIMEOUT_SECONDS="$MAIX_WAIT_SECONDS" \
    SAMPLE_SECONDS="$SAMPLE_SECONDS" \
    WRITE_RECORD=0 \
    "$PROJECT_ROOT/scripts/wait_for_maixcampro_client.sh" || true
else
  section "MaixCAM verification skipped"
fi

if [ "$RUN_SLAM" = "1" ]; then
  run_step "SLAM readiness" env SAMPLE_SECONDS="$SAMPLE_SECONDS" "$PROJECT_ROOT/scripts/check_slam_readiness.sh" || true
else
  section "SLAM readiness skipped"
fi

if [ "$RUN_STATUS" = "1" ]; then
  run_step "Three-part field status" env SAMPLE_SECONDS="$SAMPLE_SECONDS" "$PROJECT_ROOT/scripts/check_three_part_status.sh" --write-record || true
else
  section "Three-part status skipped"
fi

if [ "$RUN_AUDIT" = "1" ]; then
  run_step "Strict completion audit" "$PROJECT_ROOT/scripts/audit_completion_gates.sh" --write-record || true
else
  section "Strict audit skipped"
fi

section "Summary"
if [ "$FAIL" -eq 0 ]; then
  echo "POST_HARDWARE_VERIFY_OK"
else
  echo "POST_HARDWARE_VERIFY_NOT_READY"
fi
if [ "$WRITE_RECORD" = "1" ]; then
  echo "record: $RECORD_FILE"
fi

exit "$FAIL"
