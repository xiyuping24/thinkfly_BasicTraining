#!/usr/bin/env bash
# The only writable host mount is a newly created, private evidence directory.
set -eo pipefail
mode=${1:-classroom}
case "$mode" in classroom|shell|sitl) ;; *) echo "usage: bash ros2/lab.sh [classroom|shell|sitl]" >&2; exit 2;; esac
root=$(cd "$(dirname "$0")" && pwd)
evidence=$(mktemp -d -t thinkfly-humble.XXXXXXXX)
echo "实验记录 $evidence"
image=${TRAINING_ROS2_IMAGE:-osrf/ros@sha256:3d87cf339919a85cff7743ec9ba5e7ec81ccc26c9f722f1c7a6af5008dfdc128}
opts=(--rm --init --pull never --network none --read-only --cap-drop ALL
  --security-opt no-new-privileges --user "$(id -u):$(id -g)"
  --tmpfs /tmp:rw,exec,mode=1777,size=2g --shm-size=192m
  -e HOME=/tmp -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=63
  -v "$root:/lesson:ro" -v "$evidence:/evidence:rw")
if [ "$mode" = shell ]; then opts+=(-it --name thinkfly-humble-lab); fi
if [ "$mode" = sitl ]; then
  mkdir -m 700 "$evidence/link"
  opts+=(-e TRAINING_LINK=/evidence/link)
  /usr/bin/python3 "$root/scripts/host_sitl.py" "$evidence" &
  backend=$!
  trap 'kill -TERM "$backend" 2>/dev/null || true; wait "$backend" || true' EXIT
  for ((i=0; i<200; i++)); do
    [[ -S "$evidence/link/noetic" ]] && break
    kill -0 "$backend" 2>/dev/null || { echo "后端启动失败，请看 $evidence" >&2; exit 1; }
    sleep .25
  done
  [[ -S "$evidence/link/noetic" ]] || { echo "后端未就绪" >&2; exit 1; }
fi
docker run "${opts[@]}" "$image" bash /lesson/scripts/in_container.sh "$mode"
