#!/usr/bin/env bash
# Rebuild only the Gazebo Classic plugins loaded by the course Iris on this OS.
set -eo pipefail
px4=${PX4_ROOT:-"$HOME/PX4_Firmware"}
build="$px4/build/px4_sitl_default"
source_dir="$px4/Tools/sitl_gazebo"
[[ -f "$source_dir/models/iris/iris.sdf" && -x "$build/bin/px4" && -f "$build/mavlink/mavlink_types.h" ]] || {
  echo "Set PX4_ROOT to the course PX4 v1.13.2 tree with the SITL firmware, generated MAVLink headers and Iris SDF." >&2
  exit 1
}
cmake -S "$source_dir" -B "$build/build_gazebo" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_ROS_PLUGINS=OFF -DBUILD_GSTREAMER_PLUGIN=ON \
  -D_MAVLINK_INCLUDE_DIR="$build/mavlink"
cmake --build "$build/build_gazebo" --parallel "${JOBS:-2}" --target \
  gazebo_motor_model gazebo_multirotor_base_plugin gazebo_gps_plugin gazebo_groundtruth_plugin \
  gazebo_magnetometer_plugin gazebo_barometer_plugin gazebo_mavlink_interface gazebo_imu_plugin
