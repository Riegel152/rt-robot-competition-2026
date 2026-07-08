#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
MAP_NAME="${MAP_NAME:-indoor_01}"
MAP_FILE="${MAP_FILE:-$PROJECT_ROOT/maps/${MAP_NAME}.yaml}"
SAMPLE_SECONDS="${SAMPLE_SECONDS:-1}"
TOPIC_SAMPLE_TIMEOUT_SECONDS="${TOPIC_SAMPLE_TIMEOUT_SECONDS:-3}"
START_SENSORS="${START_SENSORS:-1}"
START_MAPPING=0
START_NAVIGATION=0
SAVE_MAP=0
WRITE_RECORD="${WRITE_RECORD:-1}"
RECORD_FILE=""
REQUIRE_REAL_STM32_ODOM="${REQUIRE_REAL_STM32_ODOM:-1}"
ALLOW_MOCK_ODOM="${ALLOW_MOCK_ODOM:-0}"

usage() {
  cat <<'EOF'
Usage: ./scripts/verify_slam_navigation_pipeline.sh [options]

Safe RK-side verifier for the LiDAR SLAM/navigation pipeline.

Safety:
  - Does not publish /cmd_vel or send navigation goals.
  - Does not enable cmd_vel_mux or STM32 motion control.
  - Only starts sensors, gmapping, map saving, or move_base when explicitly
    requested and readiness gates pass.

Options:
  --quick              Use short sample windows.
  --no-start-sensors   Do not start safe LiDAR/static-TF bring-up.
  --start-mapping      Start gmapping only if /scan, /odom, and TF are ready.
  --save-map           Save map after /map is live.
  --start-navigation   Start move_base only if a map file exists and odom is live.
  --allow-mock-odom    Allow force_mock/mock odom for bench software tests only.
  --map-name=NAME      Map base name under maps/. Default: indoor_01.
  --map-file=PATH      Existing map yaml for navigation.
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
    --no-start-sensors)
      START_SENSORS=0
      ;;
    --start-mapping)
      START_MAPPING=1
      ;;
    --save-map)
      SAVE_MAP=1
      ;;
    --start-navigation)
      START_NAVIGATION=1
      ;;
    --allow-mock-odom)
      ALLOW_MOCK_ODOM=1
      ;;
    --map-name=*)
      MAP_NAME="${arg#*=}"
      MAP_FILE="$PROJECT_ROOT/maps/${MAP_NAME}.yaml"
      ;;
    --map-file=*)
      MAP_FILE="${arg#*=}"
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
    RECORD_FILE="$PROJECT_ROOT/docs/03_test_records/$(date +%Y-%m-%d_%H%M%S)_slam_navigation_pipeline.md"
  fi
  exec > >(tee "$RECORD_FILE") 2>&1
fi

FAIL=0
SLAM_READY=0
MAP_LIVE=0
NAV_READY=0
LOG_DIR="$PROJECT_ROOT/logs/slam_navigation_pipeline"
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

topic_has_sample() {
  local topic="$1"
  timeout -k 1s "${TOPIC_SAMPLE_TIMEOUT_SECONDS}s" rostopic echo -n 1 "$topic" >/dev/null 2>&1
}

node_exists() {
  timeout -k 1s 3s rosnode list 2>/dev/null | grep -qx "$1"
}

start_bg() {
  local name="$1"
  shift
  section "Start $name"
  printf 'command:'
  printf ' %q' "$@"
  printf '\n'
  nohup "$@" > "$LOG_DIR/$name.log" 2>&1 < /dev/null &
  echo "started $name pid=$! log=$LOG_DIR/$name.log"
  sleep 2
}

echo "# SLAM Navigation Pipeline Verification"
echo
echo "- Generated: $(date -Is)"
echo "- Project: $PROJECT_ROOT"
echo "- MAP_NAME: $MAP_NAME"
echo "- MAP_FILE: $MAP_FILE"
echo "- SAMPLE_SECONDS: $SAMPLE_SECONDS"
echo "- TOPIC_SAMPLE_TIMEOUT_SECONDS: $TOPIC_SAMPLE_TIMEOUT_SECONDS"
echo "- START_SENSORS=$START_SENSORS START_MAPPING=$START_MAPPING SAVE_MAP=$SAVE_MAP START_NAVIGATION=$START_NAVIGATION"
echo "- REQUIRE_REAL_STM32_ODOM=$REQUIRE_REAL_STM32_ODOM ALLOW_MOCK_ODOM=$ALLOW_MOCK_ODOM"
echo
echo "Safety: no navigation goal or chassis motion command is published by this script."

if [ "$START_SENSORS" = "1" ]; then
  run_step "Safe LiDAR/static-TF bring-up" env \
    DRY_RUN=0 \
    START_LIDAR=1 \
    START_STATIC_TF=1 \
    START_VISION=0 \
    CHECK_TOPIC_TIMEOUT=10 \
    "$PROJECT_ROOT/scripts/start_real_sensors_safe.sh" || true
fi

if run_step "SLAM readiness gate" env \
  SAMPLE_SECONDS="$SAMPLE_SECONDS" \
  REQUIRE_REAL_STM32_ODOM="$REQUIRE_REAL_STM32_ODOM" \
  ALLOW_MOCK_ODOM="$ALLOW_MOCK_ODOM" \
  "$PROJECT_ROOT/scripts/check_slam_readiness.sh"; then
  SLAM_READY=1
fi

section "Current SLAM Inputs"
if topic_has_sample /scan; then
  echo "scan=sample"
else
  echo "scan=missing"
fi
if topic_has_sample /odom; then
  if [ "$ALLOW_MOCK_ODOM" = "1" ]; then
    echo "odom=sample_mock_allowed"
  else
    echo "odom=sample"
  fi
else
  echo "odom=missing"
fi
if topic_has_sample /map; then
  echo "map=sample"
  MAP_LIVE=1
else
  echo "map=missing"
fi

if [ "$START_MAPPING" = "1" ]; then
  if [ "$SLAM_READY" = "1" ]; then
    if node_exists /slam_gmapping; then
      section "Mapping"
      echo "slam_gmapping=already_running"
    else
      start_bg slam_mapping "$PROJECT_ROOT/scripts/start_slam_mapping.sh" \
        start_lidar:=false \
        start_static_laser_tf:=false
    fi
    if timeout -k 1s 20s rostopic echo -n 1 /map >/dev/null 2>&1; then
      echo "mapping_map_sample=ok"
      MAP_LIVE=1
    else
      echo "mapping_map_sample=missing"
      FAIL=1
    fi
  else
    section "Mapping skipped"
    echo "reason=SLAM readiness gate is not satisfied"
  fi
else
  section "Mapping skipped"
  echo "reason=not requested"
fi

if [ "$SAVE_MAP" = "1" ]; then
  if [ "$MAP_LIVE" = "1" ] && [ "$SLAM_READY" = "1" ]; then
    run_step "Save SLAM map" env \
      MAP_NAME="$MAP_NAME" \
      "$PROJECT_ROOT/scripts/save_slam_map.sh" || true
  elif [ "$MAP_LIVE" = "1" ]; then
    section "Map save skipped"
    echo "reason=/map is live but SLAM readiness is not satisfied for this mode"
    if [ "$ALLOW_MOCK_ODOM" != "1" ]; then
      echo "hint=use --allow-mock-odom only for bench/mock maps, or wait for real STM32 odom"
    fi
    FAIL=1
  else
    section "Map save skipped"
    echo "reason=/map is not live"
    FAIL=1
  fi
fi

if [ -f "$MAP_FILE" ]; then
  echo "map_file_exists=1 path=$MAP_FILE"
else
  echo "map_file_exists=0 path=$MAP_FILE"
fi

if [ "$START_NAVIGATION" = "1" ]; then
  if [ -f "$MAP_FILE" ] && [ "$SLAM_READY" = "1" ]; then
    if node_exists /move_base; then
      section "Navigation"
      echo "move_base=already_running"
    else
      start_bg navigation "$PROJECT_ROOT/scripts/start_navigation.sh" map_file:="$MAP_FILE"
    fi
    if timeout -k 1s 15s rostopic list 2>/dev/null | grep -qx /nav/cmd_vel; then
      echo "navigation_cmd_topic=live"
      NAV_READY=1
    else
      echo "navigation_cmd_topic=missing"
      FAIL=1
    fi
  else
    section "Navigation skipped"
    echo "reason=map file is missing or SLAM readiness is not satisfied for this mode"
    if [ "$ALLOW_MOCK_ODOM" != "1" ]; then
      echo "hint=real STM32 odom is required for field navigation checks"
    fi
  fi
else
  section "Navigation skipped"
  echo "reason=not requested"
fi

section "Next Commands"
if [ "$SLAM_READY" != "1" ]; then
  cat <<'EOF'
SLAM is waiting for chassis odometry:

  STM32_PORT=/dev/ttyCH341USB0 ./scripts/verify_stm32_chassis_pipeline.sh --quick --write-record

After real /odom and odom -> base_link are live:

  ./scripts/verify_slam_navigation_pipeline.sh --start-mapping --write-record

For bench-only software checks with mock odometry:

  ./scripts/verify_slam_navigation_pipeline.sh --allow-mock-odom --start-mapping --write-record
EOF
elif [ "$MAP_LIVE" != "1" ]; then
  cat <<EOF
SLAM inputs are ready. Start mapping and save a map:

  ./scripts/verify_slam_navigation_pipeline.sh --start-mapping --save-map --map-name="$MAP_NAME" --write-record
EOF
elif [ ! -f "$MAP_FILE" ]; then
  cat <<EOF
A /map topic is live, but the target map file is missing. Save it:

  MAP_NAME="$MAP_NAME" ./scripts/save_slam_map.sh
EOF
else
  cat <<EOF
Map file is available. Start navigation without sending a goal:

  ./scripts/verify_slam_navigation_pipeline.sh --start-navigation --map-file="$MAP_FILE" --write-record
EOF
fi

section "Summary"
if [ "$SLAM_READY" = "1" ] && { [ "$MAP_LIVE" = "1" ] || [ -f "$MAP_FILE" ]; }; then
  if [ "$ALLOW_MOCK_ODOM" = "1" ]; then
    echo "SLAM_NAVIGATION_PIPELINE_READY_FOR_BENCH_MOCK_TEST"
  else
    echo "SLAM_NAVIGATION_PIPELINE_READY_FOR_FIELD_TEST"
  fi
else
  echo "SLAM_NAVIGATION_PIPELINE_NOT_READY"
  FAIL=1
fi
if [ "$WRITE_RECORD" = "1" ]; then
  echo "record: $RECORD_FILE"
fi

exit "$FAIL"
