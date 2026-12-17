#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
source ~/morai_ws/install/setup.bash
exec 9<run_lidar.sh
flock -n 9 || exit 1
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
mkdir -p validation/perception
out=$(mktemp -d validation/perception/live.XXXXXX)
echo "$out"
old=$(sysctl -n net.core.rmem_max)
kids=()
cleanup(){
  for pid in "${kids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  wait || true
  grep '^Udp:' /proc/net/snmp > "$out/end"
  if [[ -e "$out/restore" ]]; then sudo sysctl -w net.core.rmem_max="$old"; fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
if ((old<16777216)) && [[ ${1:-} != --current ]]; then
  sudo -v
  echo "$old" > "$out/restore"
  sudo sysctl -w net.core.rmem_max=16777216
fi
grep '^Udp:' /proc/net/snmp > "$out/start"
sysctl net.core.rmem_max > "$out/buffer"
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/dds/udp4.xml"
python3 tools/porter_lidar_view.py > "$out/view.log" 2>&1 &
kids+=("$!")
python3 tools/perception/node.py > "$out/boxes.jsonl" 2>"$out/node.log" &
kids+=("$!")
rviz2 -d tools/perception/boxes.rviz --ros-args -r /tf:=/porter2/lidar/tf > "$out/rviz.log" 2>&1 &
kids+=("$!")
wait -n
