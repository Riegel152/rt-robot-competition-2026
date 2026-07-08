#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
SRC="$PROJECT_ROOT/firmware/stm32f4_rtthread/gait/rt_robot_gait.c"
INC_GAIT="$PROJECT_ROOT/firmware/stm32f4_rtthread/gait"
INC_PROTOCOL="$PROJECT_ROOT/firmware/stm32f4_rtthread/protocol"
OUT="/tmp/rt_robot_gait_test"

if ! command -v gcc >/dev/null 2>&1; then
  echo "GCC_MISSING"
  exit 2
fi

gcc -Wall -Wextra -Werror -DRT_ROBOT_GAIT_TEST \
  -I "$INC_GAIT" \
  -I "$INC_PROTOCOL" \
  "$SRC" \
  -lm \
  -o "$OUT"
"$OUT"
