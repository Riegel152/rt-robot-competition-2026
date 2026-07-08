#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
RK_USB_IP="${RK_USB_IP:-10.103.141.100}"
MAIX_IP="${MAIX_IP:-10.103.141.1}"
BRIDGE_PORT="${BRIDGE_PORT:-9100}"
WAIT_SECONDS="${WAIT_SECONDS:-60}"
SAMPLE_SECONDS="${SAMPLE_SECONDS:-2}"
RECORD_DURATION="${RECORD_DURATION:-10}"
REQUIRE_DETECTIONS="${REQUIRE_DETECTIONS:-1}"
START_HTTP_SERVER="${START_HTTP_SERVER:-1}"
START_VISION_STACK="${START_VISION_STACK:-1}"
START_REACTION="${START_REACTION:-1}"
AUTO_SELECT_MIN_COUNT="${AUTO_SELECT_MIN_COUNT:-3}"
AUTO_SELECT_MIN_SCORE="${AUTO_SELECT_MIN_SCORE:-0.5}"
WRITE_RECORD="${WRITE_RECORD:-1}"
QUICK_MODE=0
RECORD_FILE=""

usage() {
  cat <<'EOF'
Usage: ./scripts/verify_maixcampro_vision_pipeline.sh [--quick] [--allow-empty] [--write-record] [--no-record]

End-to-end MaixCAM Pro vision bring-up verifier from the RK side.

It is safe for chassis bring-up:
  - Does not publish /cmd_vel.
  - Only starts the RK vision bridge, target selector, and optional reaction
    topic publisher.
  - Does not enable cmd_vel_mux or STM32 motion control.

Environment:
  WAIT_SECONDS=N              wait for MaixCAM client connection/sample
  RECORD_DURATION=N           sample duration after connection
  REQUIRE_DETECTIONS=0|1      require nonempty detections; default 1
  START_HTTP_SERVER=0|1       ensure RK installer server is available
  START_VISION_STACK=0|1      ensure RK vision stack is running
  START_REACTION=0|1          include reaction topic node when starting stack
  AUTO_SELECT_MIN_COUNT=N     minimum count for auto target suggestion
  AUTO_SELECT_MIN_SCORE=S     minimum score for auto target suggestion
EOF
}

for arg in "$@"; do
  case "$arg" in
    --quick)
      QUICK_MODE=1
      WAIT_SECONDS=5
      SAMPLE_SECONDS=1
      RECORD_DURATION=3
      ;;
    --allow-empty)
      REQUIRE_DETECTIONS=0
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

if [ "$WRITE_RECORD" = "1" ]; then
  if [ -z "$RECORD_FILE" ]; then
    mkdir -p "$PROJECT_ROOT/docs/03_test_records"
    RECORD_FILE="$PROJECT_ROOT/docs/03_test_records/$(date +%Y-%m-%d_%H%M%S)_maixcampro_vision_pipeline.md"
  fi
  exec > >(tee "$RECORD_FILE") 2>&1
fi

FAIL=0
SAMPLE_FILE=""
LOG_DIR="$PROJECT_ROOT/logs/maixcampro_vision_pipeline"
mkdir -p "$LOG_DIR"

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

node_exists() {
  timeout -k 1s 3s rosnode list 2>/dev/null | grep -qx "$1"
}

bridge_listening() {
  ss -ltn 2>/dev/null | grep -q ":$BRIDGE_PORT"
}

start_vision_stack_bg() {
  local reaction_arg="false"
  if [ "$START_REACTION" = "1" ] || [ "$START_REACTION" = "true" ]; then
    reaction_arg="true"
  fi

  section "Start RK vision stack"
  printf 'command: %q %q %q %q\n' \
    "$PROJECT_ROOT/scripts/start_vision_stack_config.sh" \
    start_bridge:=true \
    start_target_selector:=true \
    start_reaction:="$reaction_arg"
  nohup "$PROJECT_ROOT/scripts/start_vision_stack_config.sh" \
    start_bridge:=true \
    start_target_selector:=true \
    start_reaction:="$reaction_arg" \
    > "$LOG_DIR/vision_stack.log" 2>&1 < /dev/null &
  echo "started vision_stack pid=$! log=$LOG_DIR/vision_stack.log"
  sleep 2
  if bridge_listening; then
    echo "STEP_RESULT=PASS name=Start RK vision stack"
  else
    echo "STEP_RESULT=FAIL name=Start RK vision stack reason=bridge_not_listening"
    FAIL=1
  fi
}

echo "# MaixCAM Pro Vision Pipeline Verification"
echo
echo "- Generated: $(date -Is)"
echo "- Project: $PROJECT_ROOT"
echo "- RK_USB_IP: $RK_USB_IP"
echo "- MAIX_IP: $MAIX_IP"
echo "- BRIDGE_PORT: $BRIDGE_PORT"
echo "- WAIT_SECONDS: $WAIT_SECONDS"
echo "- RECORD_DURATION: $RECORD_DURATION"
echo "- REQUIRE_DETECTIONS: $REQUIRE_DETECTIONS"
echo "- QUICK_MODE: $QUICK_MODE"

if [ "$START_HTTP_SERVER" = "1" ]; then
  run_step "Ensure MaixCAM installer server" "$PROJECT_ROOT/scripts/serve_maixcampro_package.sh" start || true
fi

section "Network"
ip -br addr 2>/dev/null | grep -E "(${RK_USB_IP}|usb|enx|eth0)" || true
if ping -c 1 -W 1 "$MAIX_IP" >/dev/null 2>&1; then
  echo "maix_ping=ok"
else
  echo "maix_ping=failed"
  FAIL=1
fi

if [ "$START_VISION_STACK" = "1" ]; then
  if node_exists /maixcampro_bridge && bridge_listening; then
    section "RK Vision Stack"
    echo "vision_stack=already_running"
  else
    start_vision_stack_bg
  fi
fi

run_step "Wait for MaixCAM client and detection stream" env \
  TIMEOUT_SECONDS="$WAIT_SECONDS" \
  SAMPLE_SECONDS="$SAMPLE_SECONDS" \
  REQUIRE_NONEMPTY="$REQUIRE_DETECTIONS" \
  WRITE_RECORD=0 \
  "$PROJECT_ROOT/scripts/wait_for_maixcampro_client.sh" || true

if [ "$FAIL" -eq 0 ]; then
  SAMPLE_FILE="$PROJECT_ROOT/docs/03_test_records/$(date +%Y-%m-%d_%H%M%S)_vision_detection_samples.md"
  run_step "Record vision detection samples" env \
    DURATION="$RECORD_DURATION" \
    OUTPUT="$SAMPLE_FILE" \
    "$PROJECT_ROOT/scripts/record_vision_detection_samples.sh" || true

  if [ -f "$SAMPLE_FILE" ]; then
    section "Sample Summary"
    sed -n '1,120p' "$SAMPLE_FILE"

    section "Target Candidate Dry Run"
    "$PROJECT_ROOT/scripts/select_vision_target_from_samples.sh" \
      --sample-file="$SAMPLE_FILE" \
      --auto \
      --dry-run \
      --min-count="$AUTO_SELECT_MIN_COUNT" \
      --min-score="$AUTO_SELECT_MIN_SCORE" || true
  fi
fi

section "Next Commands"
if [ "$FAIL" -eq 0 ]; then
  cat <<EOF
Vision pipeline has a real MaixCAM sample. If the dry-run target looks right:

  ./scripts/select_vision_target_from_samples.sh --sample-file="$SAMPLE_FILE" --auto --min-count="$AUTO_SELECT_MIN_COUNT" --min-score="$AUTO_SELECT_MIN_SCORE"
  ./scripts/start_vision_stack_config.sh start_bridge:=false start_target_selector:=true start_reaction:=true
EOF
else
  cat <<EOF
MaixCAM client is not producing usable detections yet.

Run this on MaixCAM Pro:

  wget -O - http://${RK_USB_IP}:18080/install_maixcampro_from_rk.sh | sh

If wget streaming is unsupported:

  curl -L http://${RK_USB_IP}:18080/install_maixcampro_from_rk.sh | sh

Then rerun on RK:

  ./scripts/verify_maixcampro_vision_pipeline.sh
EOF
fi

section "Summary"
if [ "$FAIL" -eq 0 ]; then
  echo "MAIXCAMPRO_VISION_PIPELINE_OK"
else
  echo "MAIXCAMPRO_VISION_PIPELINE_NOT_READY"
fi
if [ "$WRITE_RECORD" = "1" ]; then
  echo "record: $RECORD_FILE"
fi

exit "$FAIL"
