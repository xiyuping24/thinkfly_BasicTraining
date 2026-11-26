#!/usr/bin/env bash
# Attach native MAVROS to the local SITL. Add flight:=true for offboard control.
set -eo pipefail
workspace=$(cd "$(dirname "$0")/.." && pwd)
if [[ ! -f /opt/ros/humble/setup.bash || ! -f "$workspace/install/local_setup.bash" ]]; then
  echo "请在已构建本工作空间的 ROS 2 Humble 环境中运行。" >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
source "$workspace/install/local_setup.bash"
exec ros2 launch training_flight_bridge native_mavros.launch.py "$@"
