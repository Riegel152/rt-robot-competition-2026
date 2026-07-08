#!/usr/bin/env bash
set -o pipefail

PROJECT_ROOT="/home/zonesion/Desktop/rt_robot_competition_2026"
set +u
source "$PROJECT_ROOT/scripts/setup_env.sh" >/dev/null
set -u

LOG_DIR="$PROJECT_ROOT/logs/smoke/all"
mkdir -p "$LOG_DIR"

TESTS=(
  smoke_vision_reaction.sh
  smoke_cmd_vel_mux.sh
  smoke_stm32_protocol_c.sh
  smoke_rt_robot_gait_c.sh
  smoke_hiwonder_bus_servo_controller_c.sh
  smoke_stm32_serial_with_pty.sh
  smoke_slam_with_mocks.sh
  smoke_navigation_with_mocks.sh
  smoke_integrated_with_mocks.sh
)

FAILURES=0

for test in "${TESTS[@]}"; do
  name="${test%.sh}"
  log="$LOG_DIR/$name.log"
  printf '\n== %s ==\n' "$test"
  if "$PROJECT_ROOT/scripts/$test" > "$log" 2>&1; then
    echo "PASS $test"
    tail -n 12 "$log"
  else
    code="$?"
    echo "FAIL $test exit=$code"
    tail -n 40 "$log"
    FAILURES=$((FAILURES + 1))
  fi
done

printf '\n== Summary ==\n'
if [ "$FAILURES" -eq 0 ]; then
  echo "ALL_SMOKE_TESTS_PASS"
else
  echo "SMOKE_TEST_FAILURES=$FAILURES"
fi
echo "logs: $LOG_DIR"

exit "$FAILURES"
