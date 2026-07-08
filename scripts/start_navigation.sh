#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
MAP_FILE="${MAP_FILE:-$PROJECT_ROOT/maps/indoor_map.yaml}"
EXTRA_ARGS=()

for arg in "$@"; do
  case "$arg" in
    map_file:=*)
      MAP_FILE="${arg#map_file:=}"
      ;;
    *)
      EXTRA_ARGS+=("$arg")
      ;;
  esac
done

source "$PROJECT_ROOT/scripts/setup_env.sh"
source "$PROJECT_ROOT/scripts/lib_laser_tf_args.sh"

if [ ! -f "$MAP_FILE" ]; then
  echo "ERROR: navigation map file not found: $MAP_FILE" >&2
  echo "Create one with: MAP_NAME=indoor_map ./scripts/save_slam_map.sh" >&2
  exit 2
fi

mapfile -t LASER_TF_ARGS < <(rt_robot_laser_tf_roslaunch_args)
rt_robot_print_laser_mount_status
roslaunch rt_robot_navigation move_base.launch map_file:="$MAP_FILE" "${LASER_TF_ARGS[@]}" "${EXTRA_ARGS[@]}"
