#!/bin/bash
# Use the measured profile only in the LiDAR process tree.
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
mode=${1:?original or optimized}
target=${2:-view}
case "$target" in
 view) command=(bash ./run_lidar.sh);;
 probe)
   build="$PWD/validation/dds/build"
   cmake -S tools/lidar_probe -B "$build" -DCMAKE_BUILD_TYPE=Release >&2
   cmake --build "$build" >&2
   command=("$build/probe" "${3:-65}")
   ;;
 *) exit 2;;
esac
case "$mode" in
 original) exec "${command[@]}";;
 optimized) read -r profile limit < tools/dds/selected.conf;;
 *) exit 2;;
esac
exec 8<"$0"
flock -n 8 || { echo "An optimized session is active" >&2; exit 1; }
old=$(sysctl -n net.core.rmem_max)
if ((old<limit)); then
  mkdir -p validation/dds
  backup=$(mktemp validation/dds/restore.XXXXXX)
  echo "net.core.rmem_max = $old" > "$backup"
  echo "Restore manually if interrupted: sudo sysctl -w net.core.rmem_max=$old" >&2
  sudo -v
  restore(){
    if [[ $(sysctl -n net.core.rmem_max) == "$limit" ]]; then
      sudo sysctl -w net.core.rmem_max="$old" >&2
    fi
  }
  trap restore EXIT
  trap 'exit 130' INT TERM
  sudo sysctl -w net.core.rmem_max="$limit" >&2
fi
tools/dds/select.sh "$profile" "${command[@]}"
