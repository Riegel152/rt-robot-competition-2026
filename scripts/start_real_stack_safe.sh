#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="/home/zonesion/Desktop/rt_robot_competition_2026"
set +u
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null
set -u
source "$PROJECT_ROOT/scripts/lib_serial_helpers.sh"

DRY_RUN="${DRY_RUN:-1}"
LIDAR_PORT="${LIDAR_PORT:-/dev/wheeltec_lidar}"
STM32_PORT="${STM32_PORT:-}"
MAP_FILE="${MAP_FILE:-$PROJECT_ROOT/maps/indoor_map.yaml}"
SCAN_TOPIC="${SCAN_TOPIC:-/scan}"
BASE_STATE_TOPIC="${BASE_STATE_TOPIC:-/base/state}"
ODOM_TOPIC="${ODOM_TOPIC:-/odom}"
TF_TOPIC="${TF_TOPIC:-/tf}"
VISION_CMD_TOPIC="${VISION_CMD_TOPIC:-/vision/reaction_cmd_vel}"
CMD_MUX_STATUS_TOPIC="${CMD_MUX_STATUS_TOPIC:-/cmd_vel_mux/status}"
CMD_VEL_TOPIC="${CMD_VEL_TOPIC:-/cmd_vel}"
CHECK_TOPIC_TIMEOUT="${CHECK_TOPIC_TIMEOUT:-8}"
REQUIRE_LIVE_TOPICS="${REQUIRE_LIVE_TOPICS:-1}"

START_LIDAR="${START_LIDAR:-1}"
START_STM32="${START_STM32:-1}"
START_SLAM="${START_SLAM:-1}"
START_NAVIGATION="${START_NAVIGATION:-0}"
START_VISION_REACTION="${START_VISION_REACTION:-1}"
START_CMD_MUX="${START_CMD_MUX:-0}"
ROBOT_SAFE_TO_MOVE="${ROBOT_SAFE_TO_MOVE:-0}"

LOG_DIR="$PROJECT_ROOT/logs/real_bringup"
mkdir -p "$LOG_DIR"

PIDS=()
cleanup() {
  for pid in "${PIDS[@]}"; do
    kill "$pid" >/dev/null 2>&1 || true
  done
}
trap cleanup EXIT

fail() {
  echo "ERROR: $1" >&2
  exit 2
}

topic_exists() {
  rostopic list 2>/dev/null | grep -qx "$1"
}

wait_for_topic() {
  local topic="$1"
  local label="$2"
  local timeout_seconds="${3:-$CHECK_TOPIC_TIMEOUT}"
  local deadline

  if [ "$DRY_RUN" = "1" ] || [ "$REQUIRE_LIVE_TOPICS" != "1" ]; then
    return
  fi

  echo "waiting for $label topic $topic ..."
  deadline=$((SECONDS + timeout_seconds))
  while [ "$SECONDS" -lt "$deadline" ]; do
    if topic_exists "$topic"; then
      echo "topic ready: $topic"
      return
    fi
    sleep 0.5
  done

  fail "$label topic did not become live within ${timeout_seconds}s: $topic"
}

run_or_print() {
  local name="$1"
  shift
  echo
  echo "== $name =="
  printf '%q ' "$@"
  echo
  if [ "$DRY_RUN" = "1" ]; then
    return
  fi
  "$@" > "$LOG_DIR/$name.log" 2>&1 &
  PIDS+=("$!")
  echo "started $name pid=${PIDS[-1]} log=$LOG_DIR/$name.log"
  sleep 1
}

if [ "$START_CMD_MUX" = "1" ] && [ "$ROBOT_SAFE_TO_MOVE" != "1" ]; then
  fail "START_CMD_MUX=1 requires ROBOT_SAFE_TO_MOVE=1"
fi

if [ "$START_LIDAR" = "1" ] && [ ! -e "$LIDAR_PORT" ]; then
  fail "LiDAR device not found: $LIDAR_PORT"
fi

if [ "$START_STM32" = "1" ] && [ -z "$STM32_PORT" ]; then
  mapfile -t candidates < <(rt_robot_stm32_serial_candidates)
  if [ "${#candidates[@]}" -eq 1 ]; then
    STM32_PORT="${candidates[0]}"
  else
    echo "Serial candidates: ${candidates[*]:-none}"
    fail "set STM32_PORT=/dev/<actual_tty>; LiDAR port $(rt_robot_lidar_port) is intentionally excluded"
  fi
fi

if [ "$START_STM32" = "1" ]; then
  if [ ! -e "$STM32_PORT" ]; then
    fail "STM32_PORT does not exist: $STM32_PORT"
  fi
  if rt_robot_is_lidar_serial "$STM32_PORT"; then
    fail "STM32_PORT resolves to the LiDAR port, not STM32: $STM32_PORT"
  fi
fi

if [ "$START_NAVIGATION" = "1" ] && [ ! -f "$MAP_FILE" ]; then
  fail "navigation map file not found: $MAP_FILE"
fi

echo "RT robot safe real stack launcher"
echo "DRY_RUN=$DRY_RUN"
echo "START_LIDAR=$START_LIDAR LIDAR_PORT=$LIDAR_PORT"
echo "START_STM32=$START_STM32 STM32_PORT=${STM32_PORT:-unset}"
echo "START_SLAM=$START_SLAM START_NAVIGATION=$START_NAVIGATION MAP_FILE=$MAP_FILE"
echo "START_VISION_REACTION=$START_VISION_REACTION START_CMD_MUX=$START_CMD_MUX ROBOT_SAFE_TO_MOVE=$ROBOT_SAFE_TO_MOVE"
echo "REQUIRE_LIVE_TOPICS=$REQUIRE_LIVE_TOPICS CHECK_TOPIC_TIMEOUT=$CHECK_TOPIC_TIMEOUT"

if [ "$START_LIDAR" = "1" ]; then
  run_or_print lidar roslaunch rt_robot_lidar n10p.launch serial_port:="$LIDAR_PORT"
  wait_for_topic "$SCAN_TOPIC" "LiDAR scan"
fi

if [ "$START_STM32" = "1" ]; then
  run_or_print stm32 roslaunch rt_robot_stm32_bridge stm32_bridge.launch port:="$STM32_PORT"
  wait_for_topic "$BASE_STATE_TOPIC" "STM32 base state"
  wait_for_topic "$ODOM_TOPIC" "STM32 odometry"
  wait_for_topic "$TF_TOPIC" "TF"
fi

if [ "$START_SLAM" = "1" ]; then
  wait_for_topic "$SCAN_TOPIC" "SLAM input scan"
  wait_for_topic "$ODOM_TOPIC" "SLAM input odometry"
  wait_for_topic "$TF_TOPIC" "SLAM input TF"
  run_or_print slam roslaunch rt_robot_navigation slam_gmapping.launch start_lidar:=false
fi

if [ "$START_NAVIGATION" = "1" ]; then
  run_or_print navigation roslaunch rt_robot_navigation move_base.launch map_file:="$MAP_FILE"
fi

if [ "$START_VISION_REACTION" = "1" ]; then
  run_or_print vision_reaction roslaunch rt_robot_vision_bridge vision_reaction.launch
  wait_for_topic "$VISION_CMD_TOPIC" "vision reaction command"
fi

if [ "$START_CMD_MUX" = "1" ]; then
  wait_for_topic "$BASE_STATE_TOPIC" "safe command base feedback"
  wait_for_topic "$ODOM_TOPIC" "safe command odometry"
  wait_for_topic "$TF_TOPIC" "safe command TF"
  run_or_print cmd_vel_mux roslaunch rt_robot_bringup cmd_vel_mux.launch
  wait_for_topic "$CMD_MUX_STATUS_TOPIC" "command mux status"
  wait_for_topic "$CMD_VEL_TOPIC" "final command velocity"
fi

if [ "$DRY_RUN" = "1" ]; then
  echo
  echo "Dry run only. Set DRY_RUN=0 to start processes after hardware and safety checks pass."
  exit 0
fi

echo
echo "Real stack is running. Press Ctrl+C to stop this launcher and its child processes."
wait
