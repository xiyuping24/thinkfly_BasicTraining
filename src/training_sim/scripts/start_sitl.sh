#!/usr/bin/env bash
set -eu
build_dir="$1/build/px4_sitl_default"
# Use a new parameter store on each launch. roslaunch sets a unique run ID.
work_dir="${ROS_HOME:-$HOME/.ros}/training_sitl/${ROS_RUN_ID:-$(date +%s)-$$}"
mkdir -p "$work_dir"
cd "$work_dir"
exec "$build_dir/bin/px4" "$build_dir/etc" -s etc/init.d-posix/rcS -d
