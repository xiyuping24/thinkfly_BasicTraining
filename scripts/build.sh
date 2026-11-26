#!/usr/bin/env bash
# Keep any ROS workspace sourced by .bashrc out of the training build.
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root"
unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH PKG_CONFIG_PATH
source /opt/ros/noetic/setup.bash
catkin_make -j"${JOBS:-2}" -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release "$@"
