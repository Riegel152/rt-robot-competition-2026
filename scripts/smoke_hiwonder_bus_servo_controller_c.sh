#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
SRC="$PROJECT_ROOT/firmware/stm32f4_rtthread/protocol/hiwonder_bus_servo_controller.c"
INC="$PROJECT_ROOT/firmware/stm32f4_rtthread/protocol"
OUT="/tmp/hiwonder_bus_servo_controller_test"

if ! command -v gcc >/dev/null 2>&1; then
  echo "GCC_MISSING"
  exit 2
fi

gcc -Wall -Wextra -Werror -DHIWONDER_BUS_SERVO_CONTROLLER_TEST -I "$INC" "$SRC" -o "$OUT"
"$OUT"
