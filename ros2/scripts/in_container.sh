#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
mkdir -p /tmp/ws
cd /tmp/ws
cp -R /lesson/src .
colcon build --parallel-workers 2 > /evidence/build.log 2>&1 || { tail -70 /evidence/build.log; exit 1; }
source install/setup.bash
mode=${1:-classroom}
if [ "$mode" = shell ]; then
  echo "Humble 与教学包已就绪，工作空间 /tmp/ws"
  exec bash --noprofile --norc -i
fi
colcon test --return-code-on-test-failure --parallel-workers 2 > /evidence/tests.log 2>&1 || {
  colcon test-result --verbose; tail -50 /evidence/tests.log; exit 1;
}
colcon test-result --verbose | tee /evidence/test-result.txt
sitl=false
if [ "$mode" = sitl ]; then sitl=true; fi
ros2 launch training_sim lab.launch.py sitl:="$sitl" > /evidence/launch.log 2>&1 &
launch_pid=$!
# A non-interactive Bash starts background jobs with SIGINT ignored. Give
# launch a bounded SIGTERM grace period; Docker removes remaining processes.
stop_launch() {
  kill -TERM "$launch_pid" 2>/dev/null || return 0
  for ((i=0; i<30; i++)); do
    kill -0 "$launch_pid" 2>/dev/null || return 0
    sleep .1
  done
}
trap stop_launch EXIT
timeout 155 ros2 run training_sim observer --ros-args -p sitl:="$sitl" -p trace_file:=/evidence/pid.csv | tee /evidence/flight.jsonl
timeout 15 ros2 run training_mapping save_map --ros-args -p prefix:=/evidence/live-map
