#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec 9<"${BASH_SOURCE[0]}"
flock -n 9 || { echo "Porter2 drive 이미 실행 중입니다. 기존 창을 확인하세요." >&2; exit 1; }
source /opt/ros/humble/setup.bash
source /home/a/morai_ws/install/setup.bash
exec /usr/bin/python3 "$root/tools/morai_goal_drive.py" \
    --map-dir "$root/map_data/chungbuk_uni" --entry-file "$root/routes/common_entry_prepared.json" \
    --return-file "$root/routes/common_return_prepared.json" \
    --drive --auto-external-control --use-lattice --max-kmh 20 --entry-limit-kmh 10 \
    --steer-sign -1 --throttle-limit 0.45 --curve-lateral-accel 0.8 \
    --target-acceleration 0.55 "$@"
