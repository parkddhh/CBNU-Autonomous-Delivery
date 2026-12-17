# CBNU 자율배송서비스

MORAI에서 현대 Porter2 배송차량이 충북대 MGeo 도로망을 따라 출발, 배송, 복귀하는 ROS 2 프로젝트다. 시연 모드는 횡단보도 보행자와 교차로 NPC 차량의 점유를 LiDAR로 관측하고, 주행 경로가 막히면 제동한다. 경로가 비었다고 확인되면 자동으로 주행을 이어간다.

## 인지 · 판단 · 제어

- **인지** — HDL32 원본 점군에서 차량 자체 반사를 없애고, 위치별 지면 높이를 추정해 지면과 지정 높이 범위 밖의 점을 제거한다. 남은 점을 8cm 평면 격자의 연결 성분으로 묶고 원래 점으로 박스의 위치, 크기, 방향을 계산한다. Random Forest로 Cone, Pedestrian, Vehicle, Other를 분류한다. 촬영 시각의 센서 자세를 적용해 지도 좌표로 변환하고, 정적 배경 지도 및 연속 프레임의 보행자 움직임을 확인한다.
- **판단** — Dijkstra로 방향이 있는 MGeo 도로망의 전역 경로를 만들고, Lattice가 차체의 주행 범위와 장애물 점유 및 제동거리를 검사한다. 지도에 수집된 정적 배경과 일치하는 구조물은 측정된 점유 범위를 사용한다. 센서 수신 중단, 유효하지 않은 자세, 경로 충돌에는 안전 정지 조건을 적용한다.
- **제어** — Dynamic Pure Pursuit로 조향하고 PID로 속도를 제어한다. 시연 상한은 20km/h이고 정상 곡선에서 조기 감속한다. Drive는 60Hz, Lattice는 10Hz 구성이다. 기존 MORAI `object_status` 방식은 별도의 시작 스크립트로 사용할 수 있다.
- **조작 및 시각화** — 로컬 UI에서 목적지 선택, 출발, 복귀, 초기화를 할 수 있다. RViz에는 MGeo, Global Path, 차량, 도로상 장애물, 원본 점군, 격자 연결 성분, Lattice 경로를 표시한다.

## 시연 실행

원래 설치 위치는 `/home/a/MORAI_Porter2`다. 준비된 공통 진입·복귀 경로 파일과 일부 ROS 환경 스크립트에 이 경로와 `/home/a/morai_ws`가 기록돼 있다. 다른 위치에 복원하는 경우 실행 전에 설치 경로와 준비된 경로의 원본 파일 위치를 실제 위치에 맞춰야 한다. MORAI, ROS 2 Humble, RViz, `morai_ros2_msgs`가 설치된 ROS 워크스페이스, Python의 NumPy·SciPy·OpenCV·PyYAML·PyProj를 사용한다.

MORAI에서 충북대 맵, Porter2, 32채널 LiDAR를 준비한다. 기존 Drive를 종료한 정차 상태에서 시작한다.

| 터미널 | 명령 |
| --- | --- |
| 지도 | `bash run_map.sh` |
| LiDAR·Lattice | `bash tools/lidar_hybrid/run.sh view-start20` |
| 보행자·NPC 시나리오 | `bash tools/lidar_hybrid/run.sh crossings both --run` |
| RViz | `bash tools/lidar_hybrid/run.sh view` |
| UI | 아래 명령 실행 후 출력되는 주소 열기 |

```bash
source /opt/ros/humble/setup.bash
source ~/morai_ws/install/setup.bash
/usr/bin/python3 porter_ui/server.py --map-dir map_data/chungbuk_uni
```

MORAI에서 **AV ExternalCtrl / D** 상태를 확인한 뒤 UI에서 목적지를 선택하고 **출발**을 누른다. UI가 정차·제동 확인을 거쳐 Drive를 시작한다. 목적지 도착 후 **복귀**를 누르면 기존 복귀 정지점으로 돌아간다. `net.core.rmem_max`는 아래 검증값과 비교해 설치 환경에 맞게 확인한다. 기존 `object_status` 방식의 명령은 [기존 실행 안내](RUN_5_COMMANDS.txt)에 있다.

## 검증 결과

| 항목 | 확인한 결과 | 기록 |
| --- | --- | --- |
| DDS 수신 | 커널 상한 16MiB와 DDS UDP 4MiB 설정에서 304.8초 동안 9.327Hz, 메시지 손실률 0%, 최대 수신 간격 138.1ms | [DDS 비교](validation/dds/results.txt) · [제어 주기](validation/dds/timing.txt) |
| 격자 크기 | 학습에서 제외한 451프레임을 8·4·2cm로 재생했다. 검출 건수는 같았고, 클러스터링·박스 생성 중앙값은 각각 8.94·11.44·22.71ms였다. 차량 정분류는 119·112·112/140건이었다. | [격자 비교](validation/grid_resolution.pzQQ8T/result.json) |
| 지면 높이 | 하한을 5~30cm로 비교했다. 17cm에서 라바콘 238/350, 보행자 788/813, 차량 126/140을 검출했다. | [높이 필터 비교](validation/ground_sweep_01/RESULTS.md) |
| 배경 지도 | 기준 도로 4.87km 중 3.97km를 수집했다. 저장한 한 장면에서 도로변 구조물의 배경 일치율이 28.9%에서 100%로 올라가며 불필요한 정지가 해제됐다. 주행로에 점유를 추가한 같은 재생에서 안전 정지가 작동했다. | [수집 범위](validation/hybrid_15/combined/summary.json) · [정지 재생](validation/lidar_roadside_stop.5jAN4F/atlas_replay.json) |
| 알고리즘 비교 | 격자·DBSCAN·Euclidean, Dijkstra·A*·Bellman-Ford, Dynamic Pure Pursuit·고정 Pure Pursuit·Stanley를 비교한 시험 기록 | [1차 비교](validation/repeated_ab.JAGmkU/comparison.csv) · [2차 비교](validation/second_ab.EbGTFq/comparison.csv) · [2차 인지 재생](validation/second_ab.EbGTFq/validation.json) |

25m 라바콘은 이번 격자 크기 비교의 기본 검출에서 세 크기 모두 0/70이었다. 별도로 구현한 원거리 보완 경로는 [라바콘 검출 실험](validation/range_03/RESULTS.md)에 정리했다.

## 보관 범위

실행용 Random Forest 모델, 압축 특징 데이터, 배경 지도, 설정, UI 소스와 실행 빌드, 비교 실험 요약과 일부 프레임별 결과를 포함한다. 원본 점군, ROS bag, 전체 런타임 로그, 현재 배송 상태 파일은 기존 작업 PC에 보관한다. 원본 점군 재생 코드를 실행할 때는 로컬 실험 디렉터리 구조와 저장 데이터를 함께 복원한다. MORAI 센서 및 시뮬레이터 바이너리는 기존 설치본을 사용한다.
