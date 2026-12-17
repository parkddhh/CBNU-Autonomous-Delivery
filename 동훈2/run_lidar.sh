#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "$0")" && pwd)
exec 9<"$0"
flock -n 9 || { echo "LiDAR view already running" >&2; exit 1; }
source /opt/ros/humble/setup.bash
source /home/a/morai_ws/install/setup.bash
# Scope the larger shared memory segment to this cloud publisher only.
FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$root/config/lidar_fastdds.xml}" \
/usr/bin/python3 -B "$root/tools/porter_lidar_view.py" &
view=$!
rviz2 -d "$root/tools/porter_lidar.rviz" --ros-args -r /tf:=/porter2/lidar/tf &
rviz=$!
cleanup() {
    kill "$view" "$rviz" 2>/dev/null || true
    wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
wait -n "$view" "$rviz"
