#!/usr/bin/env bash
# Explicit commands only; starting visualization never launches vehicle control.
set -eo pipefail
MORAI_WORKSPACE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/humble/setup.bash
source "$MORAI_WORKSPACE/install/setup.bash"
cd "$MORAI_WORKSPACE"
case "${1:-help}" in
  map)
    exec bash /home/a/MORAI_Map_15_Points/run_map.sh ;;
  lattice)
    echo 'DEMO profile: fixed experimental lateral envelope; road edges are not verified.'
    exec /usr/bin/python3 tools/morai_left_lattice.py --planning-mode demo --object-topic /object_status --position-source gps --cruise-kmh 5 --avoid-kmh 3 ;;
  road-aware)
    exec /usr/bin/python3 tools/morai_left_lattice.py --planning-mode road-aware --object-topic /object_status --position-source gps --cruise-kmh 5 --avoid-kmh 3 ;;
  sensor-lattice)
    echo 'GPS reference following by default. Optional background perception requests road-width avoidance only for confirmed cones or route obstacles.'
    exec env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 tools/morai_left_lattice.py --planning-mode sensor-fused --sensor-config tools/sensor_road_trial_config.json --position-source gps --cruise-kmh 5 --avoid-kmh 3 ;;
  lane-lattice)
    echo 'Camera lane-first trial: observed current and opposing lane markings required; unknown width is never mirrored. GPS 5 km/h / avoidance 3 km/h.'
    exec env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 tools/morai_left_lattice.py --planning-mode sensor-fused --sensor-config tools/camera_lane_trial_config.json --position-source gps --cruise-kmh 5 --avoid-kmh 3 ;;
  rviz-lattice)
    exec rviz2 -d tools/morai_lattice_local.rviz ;;
  rviz)
    exec rviz2 -d tools/morai_map_goal.rviz ;;
  preview)
    exec /usr/bin/python3 tools/morai_goal_drive.py --use-lattice --max-kmh 5 --control-hz 60 --steer-sign -1 ;;
  drive)
    echo 'Actual control: confirm MORAI ExternalCtrl / D, unpaused; map and lattice must remain running.'
    exec /usr/bin/python3 tools/morai_drive_diagnose.py --drive --until-arrived --steer-sign -1 ;;
  check)
    ros2 topic list -t
    for MORAI_CHECK_TOPIC in /gps /ego_vehicle_status /object_status /ctrl_cmd; do
      ros2 topic info "$MORAI_CHECK_TOPIC" || true
    done ;;
  *)
    echo 'Usage: bash tools/resume_morai.sh {map|lattice|rviz|preview|drive|check|road-aware|sensor-lattice|lane-lattice|rviz-lattice}'
    echo 'Read START_HERE_MORAI.md before actual control.' ;;
esac
