#!/bin/bash
set -e
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
source ~/morai_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1
tools/dds/select.sh udp4 python3 -B tools/lidar_classes/view.py &
viewer=$!
tools/dds/select.sh udp4 rviz2 -d "$PWD/tools/lidar_classes/view.rviz" &
rviz=$!
trap 'kill "$viewer" "$rviz" 2>/dev/null || true; wait || true' EXIT
wait -n "$viewer" "$rviz"
