#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
export ROS_LOG_DIR=/tmp
snapshot(){
  sysctl net.core.rmem_max net.core.rmem_default
  grep '^Udp:' /proc/net/snmp
  df -B1 /dev/shm
  for p in $(pgrep -x Simulator.x86_6) $(pgrep -x probe); do
    echo PID "$p"
    grep -E '/dev/shm/fastrtps_[0-9a-f]{16}$|/lib(rmw_fastrtps_cpp|fastrtps).so' /proc/$p/maps | awk '{print $NF}' | sort -u | xargs -r stat -c '%s %n'
    tr '\0' '\n' </proc/$p/environ | grep -E '^(FAST|RMW)' || true
    ss -uanmp | grep -A1 "pid=$p," || true
  done
}
for mode in "$@"; do
  out=validation/dds/${TAG:-}$mode
  mkdir "$out"
  snapshot > "$out/before"
  tools/dds/select.sh "$mode" python3 tools/lidar_probe/record.py /tmp/porter_probe/probe "$out/data" "${SECONDS_TEST:-65}" &
  job=$!
  sleep 5
  snapshot > "$out/live"
  wait "$job"
  snapshot > "$out/after"
  python3 tools/lidar_probe/report.py "$out/data" > "$out/report"
  head -1 "$out/report"
done
