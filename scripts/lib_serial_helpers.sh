#!/usr/bin/env bash

# Shared serial-port helpers for real hardware bring-up scripts.

rt_robot_lidar_port() {
  printf '%s\n' "${LIDAR_PORT:-/dev/wheeltec_lidar}"
}

rt_robot_resolved_path() {
  local path="$1"
  if [ -e "$path" ]; then
    readlink -f "$path" 2>/dev/null || true
  fi
}

rt_robot_is_lidar_serial() {
  local dev="$1"
  local lidar_port
  local dev_real
  local lidar_real

  lidar_port="$(rt_robot_lidar_port)"
  [ -e "$dev" ] || return 1
  [ -e "$lidar_port" ] || return 1

  dev_real="$(rt_robot_resolved_path "$dev")"
  lidar_real="$(rt_robot_resolved_path "$lidar_port")"
  [ -n "$dev_real" ] && [ -n "$lidar_real" ] && [ "$dev_real" = "$lidar_real" ]
}

rt_robot_all_serial_devices() {
  shopt -s nullglob
  local devices=(/dev/ttyCH341USB* /dev/ttyUSB* /dev/ttyACM*)
  if [ "${#devices[@]}" -gt 0 ]; then
    printf '%s\n' "${devices[@]}"
  fi
}

rt_robot_stm32_serial_candidates() {
  local dev
  while IFS= read -r dev; do
    [ -n "$dev" ] || continue
    if ! rt_robot_is_lidar_serial "$dev"; then
      printf '%s\n' "$dev"
    fi
  done < <(rt_robot_all_serial_devices)
}

rt_robot_describe_serial_device() {
  local dev="$1"

  [ -e "$dev" ] || return 0
  ls -l "$dev" || true
  if rt_robot_is_lidar_serial "$dev"; then
    printf 'ROLE_HINT=known_lidar alias=%s\n' "$(rt_robot_lidar_port)"
  else
    printf 'ROLE_HINT=stm32_candidate_or_unknown\n'
  fi
  udevadm info --query=property --name="$dev" 2>/dev/null | \
    grep -E 'DEVNAME=|DEVLINKS=|ID_VENDOR=|ID_MODEL=|ID_SERIAL=|ID_PATH=|ID_USB_DRIVER=' || true
}
