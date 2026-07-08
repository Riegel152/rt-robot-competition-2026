#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
DRY_RUN="${DRY_RUN:-1}"
LIDAR_PORT="${LIDAR_PORT:-/dev/wheeltec_lidar}"
SCAN_TOPIC="${SCAN_TOPIC:-/scan}"
VISION_TOPIC="${VISION_TOPIC:-/vision/detections}"
VISION_REACTION_TOPIC="${VISION_REACTION_TOPIC:-/vision/reaction_cmd_vel}"
CHECK_TOPIC_TIMEOUT="${CHECK_TOPIC_TIMEOUT:-8}"
REQUIRE_LIVE_TOPICS="${REQUIRE_LIVE_TOPICS:-1}"

START_LIDAR="${START_LIDAR:-1}"
START_STATIC_TF="${START_STATIC_TF:-1}"
START_VISION="${START_VISION:-1}"

LOG_DIR="$PROJECT_ROOT/logs/real_sensors"
mkdir -p "$LOG_DIR"

cd "$PROJECT_ROOT"
set +u
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null
set -u

fail() {
  echo "ERROR: $1" >&2
  exit 2
}

topic_exists() {
  rostopic list 2>/dev/null | grep -qx "$1"
}

node_exists() {
  rosnode list 2>/dev/null | grep -qx "$1"
}

wait_for_topic() {
  local topic="$1"
  local label="$2"
  local deadline

  if [ "$DRY_RUN" = "1" ] || [ "$REQUIRE_LIVE_TOPICS" != "1" ]; then
    return
  fi

  echo "waiting for $label topic $topic ..."
  deadline=$((SECONDS + CHECK_TOPIC_TIMEOUT))
  while [ "$SECONDS" -lt "$deadline" ]; do
    if topic_exists "$topic"; then
      echo "topic ready: $topic"
      return
    fi
    sleep 0.5
  done

  fail "$label topic did not become live within ${CHECK_TOPIC_TIMEOUT}s: $topic"
}

start_bg() {
  local name="$1"
  shift

  echo
  echo "== $name =="
  printf '%q ' "$@"
  echo

  if [ "$DRY_RUN" = "1" ]; then
    return
  fi

  nohup "$@" > "$LOG_DIR/$name.log" 2>&1 < /dev/null &
  echo "started $name pid=$! log=$LOG_DIR/$name.log"
  sleep 1
}

echo "RT robot safe real sensors launcher"
echo "DRY_RUN=$DRY_RUN"
echo "START_LIDAR=$START_LIDAR LIDAR_PORT=$LIDAR_PORT"
echo "START_STATIC_TF=$START_STATIC_TF"
echo "START_VISION=$START_VISION"
echo "REQUIRE_LIVE_TOPICS=$REQUIRE_LIVE_TOPICS CHECK_TOPIC_TIMEOUT=$CHECK_TOPIC_TIMEOUT"

if [ "$START_LIDAR" = "1" ]; then
  if [ ! -e "$LIDAR_PORT" ]; then
    fail "LiDAR device not found: $LIDAR_PORT"
  fi
  if node_exists /lslidar_driver_node || topic_exists "$SCAN_TOPIC"; then
    echo "LiDAR already appears live; skipping start."
  else
    start_bg lidar ./scripts/start_n10p_lidar.sh serial_port:="$LIDAR_PORT"
  fi
  wait_for_topic "$SCAN_TOPIC" "LiDAR scan"
fi

if [ "$START_STATIC_TF" = "1" ]; then
  if node_exists /base_to_laser_static_tf; then
    echo "base_to_laser_static_tf already running; skipping start."
  else
    start_bg base_to_laser_tf ./scripts/start_base_to_laser_tf.sh "$@"
  fi
  if [ "$DRY_RUN" != "1" ] && [ "$REQUIRE_LIVE_TOPICS" = "1" ]; then
    timeout "$CHECK_TOPIC_TIMEOUT" bash -lc \
      "source '$PROJECT_ROOT/scripts/setup_env.sh' >/dev/null && rostopic echo -n 1 /tf_static >/dev/null" || \
      fail "static TF did not publish on /tf_static"
  fi
fi

if [ "$START_VISION" = "1" ]; then
  if node_exists /maixcampro_bridge && node_exists /vision_target_selector && node_exists /vision_reaction_controller; then
    echo "vision stack already running; skipping start."
  else
    start_bg vision_stack ./scripts/start_vision_stack_config.sh \
      start_bridge:=true start_target_selector:=true start_reaction:=true
  fi
  wait_for_topic "$VISION_TOPIC" "vision detections"
  wait_for_topic "$VISION_REACTION_TOPIC" "vision reaction command"
fi

if [ "$DRY_RUN" = "1" ]; then
  echo
  echo "Dry run only. Set DRY_RUN=0 to start safe real sensor processes."
else
  echo
  echo "Safe real sensor bring-up complete."
fi
