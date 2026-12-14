#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash
source /home/a/morai_ws/install/setup.bash
exec rviz2 -d "$root/tools/morai_lattice_local.rviz" "$@"
