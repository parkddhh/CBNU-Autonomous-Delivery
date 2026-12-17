#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
export OPENBLAS_NUM_THREADS=1 PYTHONPATH="$PWD/tools/perception:$PWD/tools/lidar_link"
python3 -B tools/lidar_link/check.py
python3 -B -m unittest discover -s tools/lidar_link -p test_motion.py
for flag in --old ''; do
 python3 -B tools/drive_trial/motion_replay.py validation/lidar_link/live.6bPEwI "$flag"
done
for pair in v4YGJ2:8UXXeI rvMD9G:y7fnlG Xu8GjM:GXsIf3; do
 echo "$pair"
 python3 -B tools/drive_trial/motion_replay.py "validation/lidar_link/live.${pair%:*}" --raw "validation/drive_trial/map.${pair#*:}"
done
python3 -B tools/drive_trial/score_motion.py validation/motion/npc.5f8i9yim/raw.npz
