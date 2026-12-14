#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec 9<"${BASH_SOURCE[0]}"
flock -n 9 || { echo 'NPC 관리 노드가 이미 실행 중입니다.' >&2; exit 1; }
source /opt/ros/humble/setup.bash
source /home/a/morai_ws/install/setup.bash
exec /usr/bin/python3 -B "$root/tools/npc_manager.py" "$@"
