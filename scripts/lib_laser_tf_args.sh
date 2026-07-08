#!/usr/bin/env bash

rt_robot_laser_mount_config() {
  printf '%s\n' "${LIDAR_MOUNT_CONFIG:-${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}/configs/lidar/mount.env}"
}

rt_robot_load_laser_mount_config() {
  local config
  config="$(rt_robot_laser_mount_config)"

  BASE_FRAME="${BASE_FRAME:-base_link}"
  LASER_FRAME="${LASER_FRAME:-laser_link}"
  LASER_X="${LASER_X:-0.0}"
  LASER_Y="${LASER_Y:-0.0}"
  LASER_Z="${LASER_Z:-0.0}"
  LASER_YAW="${LASER_YAW:-0.0}"
  LASER_PITCH="${LASER_PITCH:-0.0}"
  LASER_ROLL="${LASER_ROLL:-0.0}"
  LIDAR_MOUNT_MEASURED="${LIDAR_MOUNT_MEASURED:-0}"

  if [ -f "$config" ]; then
    # shellcheck disable=SC1090
    source "$config"
  fi
}

rt_robot_laser_tf_roslaunch_args() {
  rt_robot_load_laser_mount_config
  printf '%s\n' \
    "base_frame:=${BASE_FRAME}" \
    "laser_frame:=${LASER_FRAME}" \
    "laser_x:=${LASER_X}" \
    "laser_y:=${LASER_Y}" \
    "laser_z:=${LASER_Z}" \
    "laser_yaw:=${LASER_YAW}" \
    "laser_pitch:=${LASER_PITCH}" \
    "laser_roll:=${LASER_ROLL}"
}

rt_robot_print_laser_mount_status() {
  rt_robot_load_laser_mount_config
  cat <<EOF
LiDAR mount config: $(rt_robot_laser_mount_config)
base_frame=${BASE_FRAME}
laser_frame=${LASER_FRAME}
laser_x=${LASER_X}
laser_y=${LASER_Y}
laser_z=${LASER_Z}
laser_yaw=${LASER_YAW}
laser_pitch=${LASER_PITCH}
laser_roll=${LASER_ROLL}
lidar_mount_measured=${LIDAR_MOUNT_MEASURED}
EOF
}
