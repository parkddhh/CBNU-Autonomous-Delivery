#!/bin/bash
# Only for the stationary MORAI session. No target or mode change.
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
source /home/a/morai_ws/install/setup.bash
export ROS_LOG_DIR=/tmp PYTHONDONTWRITEBYTECODE=1
out=validation/dds/control
mkdir "$out"
pids=()
previous=$(python3 tools/dds/close_map.py)
cleanup(){
  if [[ -n "${map_pid:-}" ]] && kill -0 "$map_pid" 2>/dev/null; then
    python3 tools/dds/close_map.py close $previous || true
  fi
  for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
ros2 topic info /ctrl_cmd --no-daemon --spin-time 2 | grep -Fx 'Publisher count: 0'
bash run_map.sh --goal-file "$PWD/$out/goal.json" --path-file "$PWD/$out/path.json" > "$out/map.log" 2>&1 &
map_pid=$!
bash run_lattice.sh > "$out/lattice.log" 2>&1 &
pids+=("$!")
bash run_drive.sh --manual-external-control > "$out/drive.log" 2>&1 &
pids+=("$!")
sleep 5
for pid in "$map_pid" "${pids[@]}"; do kill -0 "$pid"; done
TAG=control_ tools/dds/test.sh "$1" &
testpid=$!
ros2 topic info /object_status -v --no-daemon --spin-time 2 > "$out/objects"
wait "$testpid"
for pid in "$map_pid" "${pids[@]}"; do kill -0 "$pid"; done
