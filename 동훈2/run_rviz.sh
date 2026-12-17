#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ ${1:-} == --lidar ]]; then
    exec "$root/run_lidar.sh"
fi
source /opt/ros/humble/setup.bash
source /home/a/morai_ws/install/setup.bash
exec rviz2 -d "$root/tools/morai_lattice_local.rviz" "$@"
