#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
source "$PROJECT_ROOT/scripts/lib_laser_tf_args.sh"

rt_robot_print_laser_mount_status

if [ "${LIDAR_MOUNT_MEASURED:-0}" != "1" ]; then
  cat <<'EOF'

WARNING: LIDAR_MOUNT_MEASURED is not 1.
The current transform is a bring-up default. Measure the LiDAR position relative
to base_link before final mapping/navigation:
  LASER_X: forward from base_link origin, meters
  LASER_Y: left from base_link origin, meters
  LASER_Z: up from base_link origin, meters
  LASER_YAW/PITCH/ROLL: radians
EOF
fi

echo
echo "roslaunch args:"
rt_robot_laser_tf_roslaunch_args | sed 's/^/  /'
