#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/humble/setup.bash
source ~/morai_ws/install/setup.bash
export PYTHONPATH="$PWD/tools:$PWD/tools/lidar_classes:$PWD/tools/lidar_link:$PWD/tools/perception:$PWD/map_tools${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
rviz_cmd=(tools/dds/select.sh udp4 rviz2 -d "$PWD/tools/lidar_hybrid/view.rviz" --ros-args -r /tf:=/porter2/lidar/tf)
preview_unit=porter-lidar-preview.service

start_view_preview() {
  local mode=${1:-yield-preview}
  if systemctl --user is-active --quiet "$preview_unit"; then
    echo 'LiDAR 미리보기 서비스가 이미 실행 중입니다.'
    return 0
  fi
  if ! flock -n run_lidar.sh true; then
    echo '별도의 LiDAR 미리보기가 이미 실행 중입니다.'
    return 0
  fi
  local name
  local -a preview_env=()
  for name in ROS_DOMAIN_ID ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER RMW_IMPLEMENTATION \
    CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE \
    RMW_FASTRTPS_USE_QOS_FROM_XML PORTER_BACKGROUND_MAP PORTER_LIDAR_CROSSINGS_FILE \
    PORTER_LIDAR_CLUSTERING PORTER_DBSCAN_EPS_M PORTER_DBSCAN_MIN_SAMPLES PORTER_EUCLIDEAN_RADIUS_M; do
    if [[ -v $name ]]; then
      preview_env+=(--setenv="$name=${!name}")
    fi
  done
  systemd-run --user --collect --quiet --unit="$preview_unit" --working-directory="$PWD" \
    --property=Type=exec --property=KillMode=mixed "${preview_env[@]}" \
    /usr/bin/bash "$PWD/tools/lidar_hybrid/run.sh" "$mode"
  echo "LiDAR 미리보기($mode)를 백그라운드에서 시작했습니다."
}

max_steer_deg=$(python3 -B -c 'from lidar_hybrid.porter_geometry import MAX_WHEEL_ANGLE_DEG; print(MAX_WHEEL_ANGLE_DEG)')
cruise_kmh=5
case "${1:-}" in
  hold)
    exec 9<run_drive.sh
    flock -n 9 || { echo 'Drive 또는 정차 확인이 실행 중입니다. 기존 창을 확인하세요.' >&2; exit 1; }
    echo 'MORAI에서 AV ExternalCtrl로 전환하세요. 브레이크 명령과 정차 피드백을 확인합니다.'
    exec /usr/bin/python3 -B tools/drive_trial/hold.py --verify-stop ;;
  check) exec python3 tools/lidar_hybrid/ready.py ;;
  view)
    start_view_preview
    exec "${rviz_cmd[@]}" ;;
  view-start) start_view_preview; exit ;;
  view-start10|view-start20|view-stop)
    exec 9<run_drive.sh
    flock -n 9 || { echo 'Drive 또는 정차 확인을 먼저 종료하세요.' >&2; exit 1; }
    if [[ "$1" == view-stop ]]; then
      exec systemctl --user stop "$preview_unit"
    fi
    preview_mode="yield-preview${1#view-start}"
    if systemctl --user is-active --quiet "$preview_unit"; then
      if [[ $(systemctl --user show "$preview_unit" -p ExecStart --value) == *" $preview_mode "* ]]; then
        echo "LiDAR 미리보기($preview_mode)가 이미 실행 중입니다."
        exit 0
      fi
      systemctl --user stop "$preview_unit"
    fi
    flock -n run_lidar.sh true || { echo '기존 LiDAR 미리보기를 먼저 종료하세요.' >&2; exit 1; }
    start_view_preview "$preview_mode"
    exit ;;
  crossings)
    shift
    exec /usr/bin/python3 -B tools/lidar_hybrid/crossing_scenario.py "$@" ;;
  drive5|yield-drive5|yield-drive10|yield-drive20)
    ready_args=(--start)
    drive_args=(--max-kmh 5 --entry-limit-kmh 5 --max-steer-deg "$max_steer_deg")
    if [[ "$1" == yield-drive10 || "$1" == yield-drive20 ]]; then
      cruise_kmh=${1#yield-drive}
      overspeed_args=(--overspeed-stop-kmh 14)
      curve_min_kmh=3.5
      if [[ "$cruise_kmh" == 20 ]]; then
        overspeed_args=(--overspeed-stop-above-kmh 25)
        curve_min_kmh=12
      fi
      ready_args+=(--yield --max-kmh "$cruise_kmh")
      drive_args=(--max-kmh "$cruise_kmh" --entry-limit-kmh 5 --max-steer-deg "$max_steer_deg"
                  "${overspeed_args[@]}" --curve-min-kmh "$curve_min_kmh" --curve-lateral-accel 0.14)
    elif [[ "$1" == yield-drive5 ]]; then
      ready_args+=(--yield)
      drive_args+=(--overspeed-stop-kmh 7 --curve-min-kmh 3.5 --curve-lateral-accel 0.14)
    fi
    if [[ "$1" == yield-drive* ]]; then
      drive_args+=(--curve-preview-deceleration 0.35)
    fi
    python3 tools/lidar_hybrid/ready.py "${ready_args[@]}"
    exec bash run_drive.sh "${drive_args[@]}" ;;
  preview) export PORTER_LIDAR_YIELD_ONLY=0 ;;
  yield-preview|yield-preview10|yield-preview20)
    export PORTER_LIDAR_YIELD_ONLY=1
    if [[ "$1" != yield-preview ]]; then
      cruise_kmh=${1#yield-preview}
    fi
    export PORTER_BACKGROUND_MAP="${PORTER_BACKGROUND_MAP:-$PWD/validation/lidar_static_background/library_surroundings_corridor.npz}"
    export PORTER_LIDAR_CROSSINGS_FILE="${PORTER_LIDAR_CROSSINGS_FILE:-$PWD/config/lidar_crossing_scenarios.json}" ;;
  *) echo '사용법: {preview|yield-preview|yield-preview10|yield-preview20} [--view] | view | view-start | view-start10 | view-start20 | view-stop | hold | check | {drive5|yield-drive5|yield-drive10|yield-drive20} | crossings {pedestrian|vehicle|both} [--run]' >&2; exit 2 ;;
esac

exec 8<run_lidar.sh
flock -n 8 || { echo '기존 LiDAR 실행을 먼저 종료하세요.' >&2; exit 1; }
if [[ -n "${PORTER_BACKGROUND_MAP:-}" && ! -r "$PORTER_BACKGROUND_MAP" ]]; then
  echo "LiDAR 배경 지도를 읽을 수 없습니다. $PORTER_BACKGROUND_MAP" >&2
  exit 1
fi
python3 tools/lidar_hybrid/ready.py --preview

mkdir -p validation/hybrid
out=$(mktemp -d validation/hybrid/preview.XXXXXX)
echo "로그 $out"
children=()
cleanup() {
  for child in "${children[@]}"; do kill -TERM "$child" 2>/dev/null || true; done
  wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM

buffer=$(sysctl -n net.core.rmem_max 2>/dev/null || true)
printf '%s\n' "${buffer:-unavailable}" > "$out/buffer.txt"
if [[ ! $buffer =~ ^[0-9]+$ ]]; then
  echo '현재 커널 수신 버퍼를 읽을 수 없습니다.' >&2
elif ((buffer < 4194304)); then
  echo '현재 커널 수신 버퍼가 기존 LiDAR 프로필보다 작습니다.' >&2
fi

tools/dds/select.sh udp4 python3 tools/lidar_hybrid/publisher.py > "$out/detector.log" 2>&1 &
children+=("$!")
PORTER_OCCUPANCY=1 PORTER_STATIC_ROUTE=0 PORTER_SINGLE_CONE_TRIAL=0 \
  python3 tools/lidar_hybrid/adapter.py > "$out/objects.jsonl" 2> "$out/adapter.log" &
children+=("$!")
(
  exec 9<run_lattice.sh
  flock -n 9 || { echo '기존 Lattice를 먼저 종료하세요.' >&2; exit 1; }
  exec /usr/bin/python3 tools/lidar_hybrid/lattice.py \
    --map-dir "$PWD/map_data/chungbuk_uni" --return-file "$PWD/routes/common_return_prepared.json" \
    --planning-mode demo --lidar-input --cruise-kmh "$cruise_kmh" --avoid-kmh "$cruise_kmh" \
    --ego-length 5.23 --ego-width 1.9 --curve-lateral-accel 0.8 \
    --max-steer-deg "$max_steer_deg" \
    --reference-preview-uses-ego-speed \
    --transition-m 10 --max-transition-m 24 --planning-distance-limit-m 90 \
    --follow-lead-vehicle --speed-trial --speed-adaptive-candidates
) > "$out/lattice.log" 2>&1 &
children+=("$!")
pipeline=("${children[@]}")
if [[ "$PORTER_LIDAR_YIELD_ONLY" == 1 || "${2:-}" == --view ]]; then
  tools/dds/select.sh udp4 python3 tools/porter_lidar_view.py --scene-only > "$out/view.log" 2>&1 &
  children+=("$!")
fi
if [[ "${2:-}" == --view ]]; then
  "${rviz_cmd[@]}" > "$out/rviz.log" 2>&1 &
  children+=("$!")
fi
# Closing RViz should leave the sensor and planning pipeline running.
wait -n "${pipeline[@]}"
