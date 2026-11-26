#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
px4_dir=${PX4_ROOT:-$HOME/PX4_Firmware}
build_dir="$px4_dir/build/px4_sitl_default"
[[ -x "$build_dir/bin/px4" && -f "$root/devel/setup.bash" ]] || {
  echo "请先构建 PX4 SITL 和本仓库。参见 README。" >&2
  exit 2
}
unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH PKG_CONFIG_PATH GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH
source "$root/devel/setup.bash"
source "$px4_dir/Tools/setup_gazebo.bash" "$px4_dir" "$build_dir"
export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$px4_dir:$px4_dir/Tools/sitl_gazebo"
export GAZEBO_PLUGIN_PATH="$root/devel/lib:$GAZEBO_PLUGIN_PATH"
export GAZEBO_MODEL_PATH="$(rospack find training_sim)/models:$GAZEBO_MODEL_PATH"
export GAZEBO_MODEL_DATABASE_URI=""
export ROS_MASTER_URI="http://127.0.0.1:${TRAINING_ROS_PORT:-11461}"
export GAZEBO_MASTER_URI="http://127.0.0.1:${TRAINING_GAZEBO_PORT:-11462}"
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
export ROS_HOME=$(mktemp -d -t thinkfly-sitl.XXXXXXXX)
# Read the onboard link defaults from the built firmware, including locally
# customized PX4 versions. A caller can set TRAINING_FCU_URL explicitly.
mavlink_rc="$build_dir/etc/init.d-posix/px4-rc.mavlink"
rx=$(sed -nE 's/^udp_offboard_port_remote=\$\(\(([0-9]+)\+px4_instance\)\).*/\1/p' "$mavlink_rc")
tx=$(sed -nE 's/^udp_offboard_port_local=\$\(\(([0-9]+)\+px4_instance\)\).*/\1/p' "$mavlink_rc")
url=${TRAINING_FCU_URL:-udp://:${rx:-14540}@127.0.0.1:${tx:-14557}}
echo "ROS_MASTER_URI=$ROS_MASTER_URI  ROS_HOME=$ROS_HOME  FCU=$url"
cd "$ROS_HOME"
if [[ "${1:-}" == --sensors-only ]]; then
  shift
  exec roslaunch training_sim sensors.launch fcu_url:="$url" "$@"
fi
exec roslaunch "$root/scripts/demo.launch" fcu_url:="$url" "$@"
