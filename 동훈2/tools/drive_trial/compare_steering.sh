#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."

steering_args=()
case "${1:-}" in
  dynamic) ;;
  fixed) steering_args=(--fixed-lookahead-m "${2:-3.5}") ;;
  stanley) steering_args=(--stanley) ;;
  *) echo 'Usage: compare_steering.sh dynamic | fixed [lookahead metres] | stanley' >&2; exit 2 ;;
esac

source /opt/ros/humble/setup.bash
source ~/morai_ws/install/setup.bash
export PYTHONPATH="$PWD/tools:$PWD/tools/lidar_classes:$PWD/tools/lidar_link:$PWD/tools/perception:$PWD/map_tools${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
max_steer_deg=$(python3 -B -c 'from lidar_hybrid.porter_geometry import MAX_WHEEL_ANGLE_DEG; print(MAX_WHEEL_ANGLE_DEG)')

bash tools/lidar_hybrid/run.sh hold
python3 tools/lidar_hybrid/ready.py --start --yield --max-kmh 20
exec bash run_drive.sh --max-kmh 20 --entry-limit-kmh 5 --max-steer-deg "$max_steer_deg" \
  --overspeed-stop-above-kmh 25 --curve-min-kmh 12 --curve-lateral-accel 0.14 "${steering_args[@]}"
