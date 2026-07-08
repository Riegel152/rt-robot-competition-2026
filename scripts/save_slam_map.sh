#!/usr/bin/env bash
set -eo pipefail

PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
MAP_NAME="${MAP_NAME:-indoor_map}"
MAP_PATH="${MAP_PATH:-}"
DRY_RUN="${DRY_RUN:-0}"
EXTRA_ARGS=()

for arg in "$@"; do
  case "$arg" in
    map_name:=*)
      MAP_NAME="${arg#map_name:=}"
      ;;
    map_path:=*)
      MAP_PATH="${arg#map_path:=}"
      ;;
    *)
      EXTRA_ARGS+=("$arg")
      ;;
  esac
done

source "$PROJECT_ROOT/scripts/setup_env.sh"

if [ -z "$MAP_PATH" ]; then
  MAP_PATH="$PROJECT_ROOT/maps/$MAP_NAME"
fi

MAP_PATH="${MAP_PATH%.yaml}"
MAP_PATH="${MAP_PATH%.pgm}"
mkdir -p "$(dirname "$MAP_PATH")"

echo "Saving map to base path: $MAP_PATH"
if [ "$DRY_RUN" = "1" ]; then
  printf 'Dry run command: '
  printf '%q ' roslaunch rt_robot_navigation save_map.launch map_path:="$MAP_PATH" "${EXTRA_ARGS[@]}"
  echo
  exit 0
fi

roslaunch rt_robot_navigation save_map.launch map_path:="$MAP_PATH" "${EXTRA_ARGS[@]}"

if [ ! -f "$MAP_PATH.yaml" ] || [ ! -f "$MAP_PATH.pgm" ]; then
  echo "ERROR: map_saver finished but expected files are missing:" >&2
  echo "  $MAP_PATH.yaml" >&2
  echo "  $MAP_PATH.pgm" >&2
  exit 2
fi

echo "Saved map:"
ls -l "$MAP_PATH.yaml" "$MAP_PATH.pgm"
