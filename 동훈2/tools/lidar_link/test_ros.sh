#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
source ~/morai_ws/install/setup.bash
export ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 ROS_LOG_DIR=/tmp
export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/tools:$PWD/tools/perception:$PWD/map_tools:$PYTHONPATH"
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/dds/shm8.xml"
out=$(mktemp -d validation/lidar_link/isolated.XXXXXX)
echo "$out"
kids=()
trap 'kill -TERM "${kids[@]}" 2>/dev/null || true; wait' EXIT
python3 tools/perception/node.py --ros-args -p lattice_link:=true > "$out/sensor" 2>&1 &
kids+=("$!")
python3 tools/lidar_link/adapter.py > "$out/objects" 2>&1 &
kids+=("$!")
bash run_lattice.sh --lidar-input --cruise-kmh 5 --avoid-kmh 5 > "$out/lattice" 2>&1 &
kids+=("$!")
sleep 2
python3 tools/lidar_link/ros_check.py | tee "$out/report"
