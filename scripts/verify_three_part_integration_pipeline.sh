#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
RUN_SLAM="${RUN_SLAM:-1}"
RUN_VISION="${RUN_VISION:-1}"
RUN_STM32="${RUN_STM32:-1}"
RUN_STATUS="${RUN_STATUS:-1}"
RUN_SUMMARY="${RUN_SUMMARY:-1}"
ALLOW_EMPTY_VISION=0
QUICK_MODE=0
WRITE_RECORD="${WRITE_RECORD:-1}"
RECORD_FILE=""

usage() {
  cat <<'EOF'
Usage: ./scripts/verify_three_part_integration_pipeline.sh [options]

Top-level safe verifier for the three-part quadruped integration goal:
  1. LiDAR SLAM/navigation
  2. MaixCAM Pro vision
  3. STM32 chassis feedback

Safety:
  - Does not publish nonzero /cmd_vel.
  - Does not enable cmd_vel_mux or real chassis motion.
  - Does not send navigation goals.
  - Child scripts only start safe sensor/bridge processes and use an unused
    STM32 command topic.

Options:
  --quick              Use short field-debug windows.
  --no-slam           Skip SLAM/navigation pipeline.
  --no-vision         Skip MaixCAM vision pipeline.
  --no-stm32          Skip STM32 chassis pipeline.
  --no-status         Skip final three-part status script.
  --no-summary        Skip progress/next-action generation.
  --allow-empty-vision
                       Allow empty /vision/detections messages during vision
                       bring-up. Useful for testing transport before choosing
                       a target, but not enough for final completion.
  --write-record      Save output under docs/03_test_records.
  --no-record         Do not save a record.
  --record-file=PATH  Save output to a specific path.
EOF
}

for arg in "$@"; do
  case "$arg" in
    --quick)
      QUICK_MODE=1
      ;;
    --no-slam)
      RUN_SLAM=0
      ;;
    --no-vision)
      RUN_VISION=0
      ;;
    --no-stm32)
      RUN_STM32=0
      ;;
    --no-status)
      RUN_STATUS=0
      ;;
    --no-summary)
      RUN_SUMMARY=0
      ;;
    --allow-empty-vision)
      ALLOW_EMPTY_VISION=1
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
    RECORD_FILE="$PROJECT_ROOT/docs/03_test_records/$(date +%Y-%m-%d_%H%M%S)_three_part_integration_pipeline.md"
  fi
  exec > >(tee "$RECORD_FILE") 2>&1
fi

FAIL=0
STAMP="$(date +%Y-%m-%d_%H%M%S)"
RECORD_DIR="$PROJECT_ROOT/docs/03_test_records"
mkdir -p "$RECORD_DIR"

SLAM_RECORD="$RECORD_DIR/${STAMP}_slam_navigation_pipeline.md"
VISION_RECORD="$RECORD_DIR/${STAMP}_maixcampro_vision_pipeline.md"
STM32_RECORD="$RECORD_DIR/${STAMP}_stm32_chassis_pipeline.md"
STATUS_RECORD="$RECORD_DIR/${STAMP}_three_part_status.md"
SUMMARY_RECORD=""
NEXT_ACTION_RECORD=""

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
  return 0
}

child_args=()
if [ "$QUICK_MODE" = "1" ]; then
  child_args+=(--quick)
fi

echo "# Three-Part Integration Pipeline Verification"
echo
echo "- Generated: $(date -Is)"
echo "- Project: $PROJECT_ROOT"
echo "- RUN_SLAM=$RUN_SLAM RUN_VISION=$RUN_VISION RUN_STM32=$RUN_STM32 RUN_STATUS=$RUN_STATUS RUN_SUMMARY=$RUN_SUMMARY"
echo "- QUICK_MODE=$QUICK_MODE ALLOW_EMPTY_VISION=$ALLOW_EMPTY_VISION"
echo
echo "Safety: this top-level verifier does not publish nonzero motion commands."

if [ "$RUN_SLAM" = "1" ]; then
  run_step "SLAM/navigation pipeline" \
    "$PROJECT_ROOT/scripts/verify_slam_navigation_pipeline.sh" \
    "${child_args[@]}" \
    --write-record \
    "--record-file=$SLAM_RECORD"
else
  section "SLAM/navigation pipeline skipped"
fi

vision_args=("${child_args[@]}")
if [ "$ALLOW_EMPTY_VISION" = "1" ]; then
  vision_args+=(--allow-empty)
fi
if [ "$RUN_VISION" = "1" ]; then
  run_step "MaixCAM vision pipeline" \
    "$PROJECT_ROOT/scripts/verify_maixcampro_vision_pipeline.sh" \
    "${vision_args[@]}" \
    --write-record \
    "--record-file=$VISION_RECORD"
else
  section "MaixCAM vision pipeline skipped"
fi

if [ "$RUN_STM32" = "1" ]; then
  run_step "STM32 chassis pipeline" \
    "$PROJECT_ROOT/scripts/verify_stm32_chassis_pipeline.sh" \
    "${child_args[@]}" \
    --write-record \
    "--record-file=$STM32_RECORD"
else
  section "STM32 chassis pipeline skipped"
fi

if [ "$RUN_STATUS" = "1" ]; then
  run_step "Three-part field status" env \
    SAMPLE_SECONDS=1 \
    "$PROJECT_ROOT/scripts/check_three_part_status.sh" \
    --write-record \
    "--record-file=$STATUS_RECORD"
else
  section "Three-part field status skipped"
fi

if [ "$RUN_SUMMARY" = "1" ]; then
  section "Generate summaries"
  set +e
  python3 "$PROJECT_ROOT/scripts/summarize_project_progress.py" --write-record
  summary_status=$?
  python3 "$PROJECT_ROOT/scripts/next_field_actions.py" --write-record
  next_status=$?
  set -e
  if [ "$summary_status" -ne 0 ] || [ "$next_status" -ne 0 ]; then
    FAIL=1
    echo "STEP_RESULT=FAIL name=Generate summaries"
  else
    echo "STEP_RESULT=PASS name=Generate summaries"
  fi
  SUMMARY_RECORD="$(ls -1t "$RECORD_DIR"/*_project_progress_summary.md 2>/dev/null | head -n 1 || true)"
  NEXT_ACTION_RECORD="$(ls -1t "$RECORD_DIR"/*_next_field_actions.md 2>/dev/null | head -n 1 || true)"
else
  section "Summary generation skipped"
fi

section "Child Record Summary"
for record in "$SLAM_RECORD" "$VISION_RECORD" "$STM32_RECORD" "$STATUS_RECORD"; do
  if [ -f "$record" ]; then
    echo "record=$(python3 - "$PROJECT_ROOT" "$record" <<'PY'
import sys
from pathlib import Path
root = Path(sys.argv[1])
path = Path(sys.argv[2])
try:
    print(path.relative_to(root).as_posix())
except ValueError:
    print(path)
PY
)"
    grep -E 'SLAM_NAVIGATION_PIPELINE_|MAIXCAMPRO_VISION_PIPELINE_|STM32_CHASSIS_PIPELINE_|RESULT:|scan=|odom=|connected=|protocol_bytes=|bridge_base_state=|bridge_odom=' "$record" || true
  fi
done
if [ -n "$SUMMARY_RECORD" ]; then
  echo "latest_progress_summary=$SUMMARY_RECORD"
fi
if [ -n "$NEXT_ACTION_RECORD" ]; then
  echo "latest_next_actions=$NEXT_ACTION_RECORD"
fi

section "Next Field Actions"
cat <<'EOF'
Current real blockers are expected until field hardware actions are done:

1. On MaixCAM Pro, start the client:
   wget -O - http://10.103.141.100:18080/install_maixcampro_from_rk.sh | sh

2. For STM32, isolate USB-UART:
   - Disconnect USB-UART TX/RX from STM32 pins.
   - Short USB-UART TX to RX.
   - Do not short VCC.
   - Run: ./scripts/verify_stm32_chassis_pipeline.sh --loopback-only --write-record

3. After /odom and odom -> base_link are live:
   ./scripts/verify_slam_navigation_pipeline.sh --start-mapping --write-record
EOF

section "Summary"
if [ "$FAIL" -eq 0 ]; then
  echo "THREE_PART_INTEGRATION_PIPELINE_OK"
else
  echo "THREE_PART_INTEGRATION_PIPELINE_NOT_READY"
fi
if [ "$WRITE_RECORD" = "1" ]; then
  echo "record: $RECORD_FILE"
fi

exit "$FAIL"
