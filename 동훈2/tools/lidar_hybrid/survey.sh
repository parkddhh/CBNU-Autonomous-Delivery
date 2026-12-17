#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
export PYTHONPATH="$PWD/tools:$PWD/tools/lidar_classes:$PWD/tools/lidar_link:$PWD/tools/perception:$PWD/map_tools${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1

if [[ "${1:-}" == campus && $# == 3 ]]; then
  source /opt/ros/humble/setup.bash
  source ~/morai_ws/install/setup.bash
  exec /usr/bin/python3 -uB -m lidar_hybrid.campus_survey "$2" "$3"
fi

if [[ $# != 2 ]]; then
  echo '사용법: survey.sh record <새 수집 폴더> | build <수집 폴더> | preview <배경 지도 .npz>' >&2
  echo '전체 수집: survey.sh campus <새 수집 폴더> <기존 수집 폴더>' >&2
  exit 2
fi

case "$1" in
  record)
    source /opt/ros/humble/setup.bash
    source ~/morai_ws/install/setup.bash
    exec tools/dds/select.sh udp4 /usr/bin/python3 -B -m lidar_hybrid.record_background "$2" ;;
  build)
    exec /usr/bin/python3 -B -m lidar_hybrid.background_map "$2/clouds" "$2/poses.jsonl" "$2/background.npz" ;;
  preview)
    PORTER_BACKGROUND_MAP=$(realpath -e -- "$2")
    [[ -s "$PORTER_BACKGROUND_MAP" ]]
    export PORTER_BACKGROUND_MAP
    exec bash tools/lidar_hybrid/run.sh preview ;;
  *) echo '지원하는 명령은 record, build, preview입니다.' >&2; exit 2 ;;
esac
