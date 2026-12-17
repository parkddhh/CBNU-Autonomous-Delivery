#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/dds/shm8.xml"
config=$(mktemp --suffix=.rviz)
sed 's/Fixed Frame: map/Fixed Frame: porter_hdl32/; s/HDL32 intensity/Recorded HDL32 - single frame/' tools/perception/boxes.rviz > "$config"
python3 tools/perception/still.py >/dev/null &
node=$!
rviz2 -d "$config" &
rviz=$!
trap 'kill -TERM "$node" "$rviz" 2>/dev/null || true; wait; unlink "$config"' EXIT
wait -n
