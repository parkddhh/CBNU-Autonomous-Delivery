# Porter2 단일 라바콘 시험

이 기능은 MORAI 시뮬레이터용이다. 실차용이 아니다. 현재 승인할 수 있는 시험 단계는 **5km/h 사전 점검**이다. MORAI에서 자율 회피와 경로 복귀를 완료한 기록은 없다. 다른 속도로 진행하지 않는다.

## 모드 선택

저장소 루트의 ROS 2 Humble 환경에서 실행한다. 기존 모드는 기존 Map, Lattice, Drive 실행 명령을 그대로 사용한다. 대체 명령은 각각 `bash tools/lidar_link/run.sh original`과 `bash tools/lidar_link/run.sh original-drive`다. 원래의 최고 설정은 20km/h다.

LiDAR 시험은 기존 Lattice, Drive, 뷰어를 종료한 상태에서 시작한다. 기존 DDS 최적화 설정은 변경하지 않았다.

1. 호스트에서 `bash tools/perception/buffer.sh`로 기존 임시 커널 상한을 적용하고 시험이 끝날 때까지 터미널을 유지한다. 25분 후에도 자동 복구되므로 장시간 방치하지 않는다.
2. MORAI의 기존 Porter2 및 32채널 설정을 유지한다. 먼저 시뮬레이터 정차 상태와 목적지 없는 지도를 확인한다. `bash run_map.sh`로 기존 지도만 실행한다.
3. 별도 터미널에서 `bash tools/lidar_link/run.sh lidar5 --view`를 실행한다. RViz가 필요 없으면 --view를 생략한다. 센서와 어댑터, 기존 Lattice, 검증 기록기가 시작된다. 이 명령 자체는 차량을 움직이지 않는다. 출력된 validation/lidar_link/live.* 경로를 기록한다.
4. 센서, 경로, 노면, 외부 제어와 정지 응답이 확인된 전용 시뮬레이터에서만 `bash tools/lidar_link/run.sh drive5`를 실행한다. 기존 Drive가 자동 외부 제어 전환과 D 기어 요청을 할 수 있다. 이 명령은 실제 /ctrl_cmd를 발행한다. 프로그램 시작 전 마지막 25개 출력의 시각, 간격, 상태와 구독 연결을 확인한다. 이 짧은 점검만으로 물리적인 제동 성능을 판단할 수 없다. 시작 후에는 기존 지도와 배송 승인 절차가 적용된다.
5. Drive를 먼저 종료하고 정차를 확인한 뒤 LiDAR 실행 터미널과 버퍼 도우미에서 Ctrl+C를 누른다. `sysctl net.core.rmem_max`로 원래 값 212992를 확인한다.
6. `python3 tools/lidar_link/report.py validation/lidar_link/live.*`로 기록을 요약한다. 실제 주행 중 metrics.jsonl에서 /ctrl_cmd, 차량 상태, /collision_data, 계획 상태, 라바콘 위치를 비교할 수 있다. 명령 수신 간격은 물리적인 구동기 반응 시간이 아니다.

기존 방식으로 돌아갈 때는 LiDAR용 프로세스를 종료하고 기존 실행 스크립트를 쓴다. 파일까지 원상복구하려면 모든 관련 노드를 종료하고 `bash tools/lidar_link/restore.sh`를 실행한다. 기존 파일 세 개의 현재 버전을 먼저 백업한다. 새 도구와 측정 기록은 결과 보존을 위해 남겨 둔다. Lattice 파일이 바뀌면 기존 버전 검사 때문에 Drive와 Lattice를 함께 재시작한다.

## 데이터와 정지 조건

- 기본 모드는 /object_status를 그대로 구독한다. --lidar-input에서는 원본 /lidar/points → /porter2/lidar/detections → /porter2/lidar/objects → Lattice 순서다. /object_status는 별도 평가 노드에서만 읽는다. 어댑터는 ObjectStatusList.obstacle_list로 정적 충돌 영역을 전달한다.
- 측정 시각 양쪽의 map → base_link TF와 절대 장착 TF를 사용한다. 자세는 쿼터니언 보간, 위치는 선형 보간이다. GNSS 경로 기준점과 차체 기준점 간 차이는 기존 Lattice의 tracking_forward_m 2.178, tracking_left_m -0.125 설정으로 처리한다. 센서 프로필이 다르면 실행하지 않는다.
- 검출 확장 모드에서 x 범위는 -10~32m, y 범위는 ±27m다. 8cm 평면 셀을 사용한다. 12m 미만은 최소 5점, 12~18m는 3점, 18m 이상은 2점이다. 적은 점의 군집에는 크기와 높이 조건을 추가한다. 단독 한 점은 채택하지 않는다.
- 관측 두 번으로 확인한 라바콘은 1.4m 정사각형 충돌 영역으로 보존한다. 5회 이상 관측한 정적 라바콘은 최대 2초간 재검출을 기다리며 충돌 검사를 유지한다. 그 외에는 0.55초다. 가까운 사각지대에서는 통과할 때까지 영역을 유지한다. 이동 의심 또는 차량 후보는 별도 동적 회피 없이 정지 요청한다. 상대속도는 정적 표적 가정의 접근 속도다.
- 어댑터에서 180ms보다 늦은 입력은 폐기한다. Lattice는 250ms 초과 도착, 중복, 역행, 무효 표식을 거부하고 측정 시각 기준 300ms 경과 또는 발행자 수 이상이면 STOP을 요청한다. 10Hz 검사 위상에 따라 실제 요청은 더 늦어질 수 있다. Drive의 기존 제어와 정지 조건을 유지한다.
- 기존 Lattice는 후보의 곡률, 조향 변화율, 감속 거리, 회전 차체 충돌 영역과 복귀 구간을 검사한다. demo 방식에는 실제 도로 경계 보장이 없다. 실제 5km/h 통과 전에는 LiDAR 모드를 5km/h로 제한한다. 정적 제동 예산은 기존 0.7초 반응과 0.8m/s² 감속 가정이며 실측 제동거리가 아니다.

## 재현

```bash
export PYTHONPATH="$PWD/tools:$PWD/tools/perception:$PYTHONPATH"
export OPENBLAS_NUM_THREADS=1
python3 -B tools/lidar_link/check.py
python3 -B tools/lidar_link/range_report.py
python3 -B tools/lidar_link/rays.py
python3 -B tools/lidar_link/bench.py --rays
python3 -B tools/lidar_link/bench.py
bash tools/lidar_link/test_ros.sh
```

마지막 명령은 ROS_DOMAIN_ID 86을 사용한다. 기존 Lattice를 먼저 종료한다. 실제 주행 명령을 보내지 않는다. 실제 19.59m 측정에서 얻은 점을 합성 직선 전방에 배치했다. 실제 시뮬레이터의 직선 주행 기록과 구분한다.

검출 거리 시험은 정지 상태에서 시야가 열린 측방 도로에 한 개씩 배치했고, 같은 조건의 12개 프레임은 독립 주행 12회가 아니다. range_report는 실제 센서 중심 평면 거리와 0.5m 이내의 후보를 비교한다. 한 점만 남은 cal(23m)도 포함한다. 초기에 위치를 조정하던 d5와 clear는 각각 8.04m 표적이 남은 예비 측정으로 집계에서 제외했다. 빈 장면은 base다. rays는 실제 첫 발사 블록의 하향각을 이용한 단순 원뿔 모형이다. bench는 5km/h 자전거 모델에 기존 GoalControl과 LeftLattice를 사용한다. 차체 모델, 노면, 지연은 시뮬레이터와 다를 수 있다.
