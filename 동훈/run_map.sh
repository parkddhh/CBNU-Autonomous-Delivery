#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec 9<"${BASH_SOURCE[0]}"
flock -n 9 || { echo "Porter2 map 이미 실행 중입니다. 기존 창을 확인하세요." >&2; exit 1; }
source /opt/ros/humble/setup.bash
source /home/a/morai_ws/install/setup.bash
exec /usr/bin/python3 "$root/map_tools/porter2_return_map.py" --map-dir "$root/map_data/chungbuk_uni" "$@"
