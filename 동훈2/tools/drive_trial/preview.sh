#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
source ~/morai_ws/install/setup.bash
out=$(mktemp -d validation/drive_trial/map.XXXXXX)
echo "$out"
[[ $(sysctl -n net.core.rmem_max) == 16777216 ]]
ros2 topic info /ctrl_cmd | grep -x 'Publisher count: 0'
if ros2 topic info /global_path 2>/dev/null | grep -E 'Publisher count: [1-9]'; then exit 1; fi
bash run_map.sh --goal-file "$out/goal.json" --path-file "$out/path.json" --places-file "$out/places.json" >"$out/map.log" 2>&1 &
map_pid=$!
cleanup(){
  if [[ -n "$lidar_pid" ]]; then kill -TERM "$lidar_pid" 2>/dev/null || true; fi
  kill -TERM "$map_pid" 2>/dev/null || true
  sleep 2
  if grep -aqF "$out/goal.json" "/proc/$map_pid/cmdline" 2>/dev/null; then
    kill -KILL "$map_pid" 2>/dev/null || true
  fi
  wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
mkdir "$out/clouds"
export PORTER_CAPTURE_DIR="$PWD/$out/clouds"
export PORTER_SINGLE_CONE_TRIAL=1
bash tools/lidar_link/run.sh lidar5 >"$out/lidar.log" 2>&1 &
lidar_pid=$!
sleep 6
kill -0 "$map_pid" "$lidar_pid"
ros2 topic info /goal_pose | grep -x 'Subscription count: 1'
ros2 topic info /ctrl_cmd | grep -x 'Publisher count: 0'
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped '{header: {frame_id: map}, pose: {position: {x: 80.09149, y: 100.15501}, orientation: {w: 1.0}}}'
sleep 3
tail -5 "$out/map.log"
until python3 tools/lidar_link/preflight.py && python3 tools/drive_trial/check_plan.py "$out"; do
  kill -0 "$map_pid" "$lidar_pid" || exit 1
  echo '출발 차단 중. 차량 정차와 브레이크 0.8 이상, LiDAR 및 경로 상태를 확인하세요.'
  echo 'Drive 실행 금지. 준비 후 Enter로 재검사, Ctrl+C로 종료합니다.'
  read -r _ || exit 1
done
echo 'LiDAR and plan checks passed. Preview only.'
wait -n
