#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
source ~/morai_ws/install/setup.bash
export ROS_LOG_DIR=/tmp PYTHONDONTWRITEBYTECODE=1
ros2 topic info /ctrl_cmd --no-daemon --spin-time 2 | grep -Fx 'Publisher count: 0'
out=$(mktemp -d validation/perception/control.XXXXXX)
echo "$out"
bash run_lattice.sh > "$out/lattice.log" 2>&1 &
l=$!
bash run_drive.sh --manual-external-control > "$out/drive.log" 2>&1 &
d=$!
trap 'kill -TERM "$l" "$d" 2>/dev/null || true; wait' EXIT
sleep 2
kill -0 "$l" "$d"
PYTHONPATH=$PWD/tools:$PWD/map_tools:$PYTHONPATH python3 tools/perception/verify.py 14 | tee "$out/summary"
kill -0 "$l" "$d"
