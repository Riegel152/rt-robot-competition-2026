#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
DRY_RUN="${DRY_RUN:-1}"
STOP_ROSCORE="${STOP_ROSCORE:-0}"
CLEANUP_STALE_ROSNODES="${CLEANUP_STALE_ROSNODES:-1}"

cd "$PROJECT_ROOT"
set +u
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null 2>&1 || true
set -u

ROS_NODES=(
  /maixcampro_bridge
  /vision_target_selector
  /vision_reaction_controller
  /cmd_vel_mux
  /stm32_serial_bridge
  /slam_gmapping
  /move_base
  /amcl
  /map_server
  /n10p_fake_scan
  /lslidar_driver_node
  /base_to_laser_static_tf
)

PROCESS_PATTERNS=(
  'start_real_sensors_safe.sh'
  'start_maixcampro_bridge.sh'
  'maixcampro_bridge.launch'
  'vision_stack_config.launch'
  'maixcampro_bridge.py'
  'vision_target_selector.py'
  'start_vision_reaction.sh'
  'vision_reaction.launch'
  'vision_reaction_controller.py'
  'cmd_vel_mux.py'
  'stm32_serial_bridge.py'
  'slam_gmapping'
  'move_base'
  'amcl'
  'map_server'
  'lslidar'
  'static_laser_tf.launch'
  'static_transform_publisher'
  'fake_scan.py'
  'mock_maixcampro_sender.py'
  'rviz'
)

if [ "$STOP_ROSCORE" = "1" ]; then
  ROS_NODES+=(/rosout)
  PROCESS_PATTERNS+=('roscore' 'rosmaster')
fi

run_or_print() {
  printf '%q ' "$@"
  echo
  if [ "$DRY_RUN" != "1" ]; then
    "$@" || true
  fi
}

kill_pattern() {
  local pattern="$1"
  local pids=()
  local pid

  while IFS= read -r pid; do
    [ -n "$pid" ] || continue
    [ "$pid" != "$$" ] || continue
    pids+=("$pid")
  done < <(pgrep -f "$pattern" 2>/dev/null || true)

  if [ "${#pids[@]}" -eq 0 ]; then
    return
  fi

  echo "pattern: $pattern"
  ps -fp "${pids[@]}" || true
  if [ "$DRY_RUN" != "1" ]; then
    kill "${pids[@]}" >/dev/null 2>&1 || true
  fi
}

echo "RT robot project process stopper"
echo "DRY_RUN=$DRY_RUN STOP_ROSCORE=$STOP_ROSCORE CLEANUP_STALE_ROSNODES=$CLEANUP_STALE_ROSNODES"

echo
echo "== ROS nodes =="
if rosnode list >/dev/null 2>&1; then
  for node in "${ROS_NODES[@]}"; do
    if rosnode list 2>/dev/null | grep -qx "$node"; then
      run_or_print rosnode kill "$node"
    fi
  done
  rosnode list 2>/dev/null | grep '^/tf_echo_' | while read -r node; do
    run_or_print rosnode kill "$node"
  done
else
  echo "ROS master is not reachable"
fi

echo
echo "== Process patterns =="
for pattern in "${PROCESS_PATTERNS[@]}"; do
  kill_pattern "$pattern"
done

if [ "$CLEANUP_STALE_ROSNODES" = "1" ]; then
  echo
  echo "== rosnode cleanup =="
  if [ "$DRY_RUN" = "1" ]; then
    echo "printf 'y\\n' | rosnode cleanup"
  else
    printf 'y\n' | rosnode cleanup || true
  fi
fi

if [ "$DRY_RUN" = "1" ]; then
  echo
  echo "Dry run only. Set DRY_RUN=0 to stop the listed project processes."
fi
