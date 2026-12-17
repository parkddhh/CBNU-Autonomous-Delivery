ㅠ#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
exec 9<"${BASH_SOURCE[0]}"
flock -n 9 || { echo "Porter2 lattice 이미 실행 중입니다. 기존 창을 확인하세요." >&2; exit 1; }
source /opt/ros/humble/setup.bash
source /home/a/morai_ws/install/setup.bash
exec /usr/bin/python3 "$root/tools/morai_left_lattice.py" \
    --map-dir "$root/map_data/chungbuk_uni" --return-file "$root/routes/common_return_prepared.json" \
    --planning-mode demo --cruise-kmh 20 --avoid-kmh 14 \
    --ego-length 5.23 --ego-width 1.9 --curve-lateral-accel 0.8 \
    --reference-preview-uses-ego-speed \
    --transition-m 10 --max-transition-m 24 --planning-distance-limit-m 90 \
    --follow-lead-vehicle --speed-trial --speed-adaptive-candidates "$@"