#!/usr/bin/env bash
set -eo pipefail
PROJECT_ROOT="${PROJECT_ROOT:-/home/zonesion/Desktop/rt_robot_competition_2026}"
source "$PROJECT_ROOT/scripts/setup_env.sh"
source "$PROJECT_ROOT/scripts/lib_laser_tf_args.sh"

mapfile -t LASER_TF_ARGS < <(rt_robot_laser_tf_roslaunch_args)
rt_robot_print_laser_mount_status
roslaunch rt_robot_navigation static_laser_tf.launch "${LASER_TF_ARGS[@]}" "$@"
