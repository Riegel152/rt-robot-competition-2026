#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
SRC="$PROJECT_ROOT/firmware/stm32f4_rtthread/protocol/rt_robot_serial_protocol.c"
INC="$PROJECT_ROOT/firmware/stm32f4_rtthread/protocol"
OUT="/tmp/rt_robot_serial_protocol_test"

if ! command -v gcc >/dev/null 2>&1; then
  echo "GCC_MISSING"
  exit 2
fi

gcc -Wall -Wextra -Werror -DRT_ROBOT_SERIAL_PROTOCOL_TEST -I "$INC" "$SRC" -o "$OUT"
"$OUT"
echo "STM32_PROTOCOL_C_OK"
