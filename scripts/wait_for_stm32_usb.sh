#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
TIMEOUT_SECONDS="${TIMEOUT_SECONDS:-60}"
INTERVAL_SECONDS="${INTERVAL_SECONDS:-1}"
RUN_READINESS="${RUN_READINESS:-1}"

cd "$PROJECT_ROOT"
source "$PROJECT_ROOT/scripts/lib_serial_helpers.sh"

section() {
  printf '\n== %s ==\n' "$1"
}

show_serial_state() {
  local dev
  local any=0

  while IFS= read -r dev; do
    [ -n "$dev" ] || continue
    any=1
    printf -- '--- %s ---\n' "$dev"
    rt_robot_describe_serial_device "$dev"
  done < <(rt_robot_all_serial_devices)

  if [ "$any" -eq 0 ]; then
    echo "no serial devices found"
  fi
}

show_candidates() {
  local dev
  while IFS= read -r dev; do
    [ -n "$dev" ] || continue
    printf '%s\n' "$dev"
  done < <(rt_robot_stm32_serial_candidates)
}

deadline=$((SECONDS + TIMEOUT_SECONDS))

echo "Waiting for STM32 USB-UART candidate"
echo "PROJECT_ROOT=$PROJECT_ROOT"
echo "TIMEOUT_SECONDS=$TIMEOUT_SECONDS INTERVAL_SECONDS=$INTERVAL_SECONDS"
echo "LiDAR port excluded from STM32 candidates: $(rt_robot_lidar_port)"

section "Initial Serial State"
show_serial_state

while [ "$SECONDS" -le "$deadline" ]; do
  mapfile -t candidates < <(show_candidates)
  if [ "${#candidates[@]}" -gt 0 ]; then
    section "STM32 Candidate Found"
    printf 'candidates: %s\n' "${candidates[*]}"
    for dev in "${candidates[@]}"; do
      rt_robot_describe_serial_device "$dev"
    done

    if [ "${#candidates[@]}" -eq 1 ]; then
      echo
      echo "Use this port:"
      echo "  STM32_PORT=${candidates[0]} ./scripts/check_stm32_readiness.sh"
      echo "  STM32_PORT=${candidates[0]} ./scripts/verify_stm32_after_flash.sh"

      if [ "$RUN_READINESS" = "1" ]; then
        section "Readiness Check"
        STM32_PORT="${candidates[0]}" "$PROJECT_ROOT/scripts/check_stm32_readiness.sh"
      fi
    else
      echo
      echo "More than one STM32 candidate was found. Pick the one wired to the STM32:"
      for dev in "${candidates[@]}"; do
        echo "  STM32_PORT=$dev ./scripts/check_stm32_readiness.sh"
      done
    fi
    exit 0
  fi

  sleep "$INTERVAL_SECONDS"
done

section "Timeout"
echo "No STM32 candidate appeared after excluding the LiDAR serial port."
echo
show_serial_state
echo
echo "Recent USB/serial kernel messages:"
dmesg | grep -Ei 'usb|tty|ch34|ch91|acm|cdc|1a86|7523|55d4|stm' | tail -n 80 || true
echo
echo "Check:"
echo "  - USB-UART is plugged into the RK3588 board, not the PC"
echo "  - cable supports data"
echo "  - STM32/USB-UART has power"
echo "  - TTL UART wiring shares GND and crosses TX/RX"
exit 2
