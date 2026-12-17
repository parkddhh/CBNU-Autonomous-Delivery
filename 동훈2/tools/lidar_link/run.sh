#!/bin/bash
# lidar5 sends a one-time brake command sequence before starting perception.
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
source ~/morai_ws/install/setup.bash
export PYTHONPATH="$PWD/tools:$PWD/tools/perception:$PWD/map_tools:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
readonly trial_kmh=5
unset PORTER_OCCUPANCY
case "${1:-}" in
  original) exec bash run_lattice.sh ;;
  original-drive) exec bash run_drive.sh ;;
  drive5)
    python3 tools/lidar_link/preflight.py
    exec bash run_drive.sh --max-kmh "$trial_kmh" --entry-limit-kmh "$trial_kmh" ;;
  lidar5) ;;
  occupancy5) export PORTER_OCCUPANCY=1 ;;
  *) echo 'Use original | original-drive | lidar5 | occupancy5 [--view] | drive5' >&2; exit 2;;
esac
exec 8<run_lidar.sh
flock -n 8 || { echo 'Close the separate LiDAR viewer first'; exit 1; }
(
  # Share the existing Drive lock only while the brake publisher is alive.
  exec 9<run_drive.sh
  flock -n 9 || { echo 'Drive 실행 중입니다. 먼저 Drive를 종료하세요.' >&2; exit 1; }
  echo 'MORAI 연결 확인 후 5초간 자동 제동합니다.'
  exec python3 tools/drive_trial/hold.py --verify-stop
)
echo '정차 확인 완료. LiDAR와 Lattice를 시작합니다.'
mkdir -p validation/lidar_link
out=$(mktemp -d validation/lidar_link/live.XXXXXX)
echo "$out"
kids=()
cleanup(){
  for pid in "${kids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  wait || true
  grep '^Udp:' /proc/net/snmp > "$out/end"
}
trap cleanup EXIT
trap 'exit 130' INT TERM
sysctl net.core.rmem_max > "$out/buffer"
grep '^Udp:' /proc/net/snmp > "$out/start"
if (($(sysctl -n net.core.rmem_max)<4194304)); then
  echo 'Kernel buffer below validated profile. See tools/perception/buffer.sh.' >&2
fi
tools/dds/select.sh udp4 python3 tools/perception/node.py --ros-args -p lattice_link:=true > "$out/boxes.jsonl" 2>"$out/detector.log" &
kids+=("$!")
if [[ ${PORTER_OCCUPANCY:-0} == 1 ]]; then
  echo 'occupancy5: 정적 라바콘 전용. 차량·보행자 없는 MORAI 장면에서만 사용하세요.'
  PORTER_STATIC_ROUTE=0 PORTER_SINGLE_CONE_TRIAL=0 python3 tools/lidar_link/adapter.py > "$out/objects.jsonl" 2> >(tee "$out/adapter.log" >&2) &
else
  PORTER_STATIC_ROUTE=1 python3 tools/lidar_link/adapter.py > "$out/objects.jsonl" 2>"$out/adapter.log" &
fi
kids+=("$!")
if [[ ${2:-} == --view ]]; then
  tools/dds/select.sh udp4 python3 tools/porter_lidar_view.py > "$out/view.log" 2>&1 &
  kids+=("$!")
  tools/dds/select.sh udp4 rviz2 -d tools/perception/boxes.rviz --ros-args -r /tf:=/porter2/lidar/tf > "$out/rviz.log" 2>&1 &
  kids+=("$!")
fi
python3 tools/lidar_link/metrics.py "$out/metrics.jsonl" > "$out/metrics.log" 2>&1 &
kids+=("$!")
# Geometry from the user-validated MORAI_Speed20_Trial profile.
bash run_lattice.sh --lidar-input --transition-m 10 --max-transition-m 24 --planning-distance-limit-m 90 --cruise-kmh "$trial_kmh" --avoid-kmh "$trial_kmh" > "$out/lattice.log" 2>&1 &
kids+=("$!")
wait -n
