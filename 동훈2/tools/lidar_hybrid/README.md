# MORAI 5km/h 혼합 LiDAR 미리보기

첫 시나리오는 정차한 Porter2와 단일 정적 라바콘이다. 기존 Global Path와 Lattice, Drive를 사용한다. 움직이는 NPC의 경로 예측에는 이 프로필을 사용하지 않는다.

- 17cm 분류 하한으로 기존 모델을 실행한다. 물체의 관측 높이와 실제 수직 분포가 검증 표본과 크게 다른 보행자·차량 후보는 라벨 박스 대신 관측된 점유 셀로 Lattice에 전달한다.
- 분류된 라바콘·보행자·차량은 기존 충돌 여유로 검사한다. 라벨이 기각된 후보는 관측된 셀과 주행·회피 경로의 차체 범위를 검사한다. 이 경우 8cm 셀에 10cm 위치 여유와 기존 경로 샘플링 여유를 적용한다. 미관측 구간, 입력 연속성, 좌표 변환 검사는 유지한다.
- 물체 속도를 검증한 모드는 아니므로 Lattice에는 현재 시각의 충돌 영역으로 전달한다. 기존 원거리 실험의 잠정 단일 반사 판정은 주행 입력으로 사용하지 않는다.
- 저장된 LINK94 공통 진입에서는 GNSS 기준선을 유지하고 가까운 충돌만 검사한다. 도로 진입 이후 기존 Lattice로 전환한다.

## 실행

MORAI에서 기존 32채널 센서를 실행하고 차량을 정차시킨다. 기존 Lattice, Drive, LiDAR 뷰어를 종료한다. 지도 노드가 실행 중이면 그대로 두고, 실행 중이 아니면 첫 터미널에서 아래 명령을 실행한다. 기존 지도 화면에서 도서관 등 목표를 지정한다.

```bash
cd ~/MORAI_Porter2
bash run_map.sh
```

두 번째 터미널에서 미리보기를 시작한다. 이 단계는 차량 제어를 발행하지 않는다.

```bash
cd ~/MORAI_Porter2
bash tools/lidar_hybrid/run.sh preview --view
```

세 번째 터미널에서 준비 상태를 확인한다. 이 검사는 LiDAR와 Lattice의 발행자, 최신 연속 점유, 유효 경로, 정차 및 브레이크를 읽는다.

```bash
cd ~/MORAI_Porter2
bash tools/lidar_hybrid/run.sh check
```

검사를 통과하고 사용자가 실제 모의 주행을 시작할 때만 아래 명령을 실행한다. 최대 15초 동안 연속 점유와 유효 경로, 정차와 제동 상태를 확인한다. 모든 조건을 확인하면 기존 Drive를 5km/h 상한으로 시작한다. drive5 자체에 준비 검사가 포함되어 있다.

```bash
bash tools/lidar_hybrid/run.sh drive5
```

정지 이유는 미리보기 시작 시 출력된 로그 디렉터리의 objects.jsonl과 lattice.log에서 확인한다. 차체나 경로에 분류된 장애물의 보호 영역이 겹치면 정지한다. 이 경우 MORAI에서 정차 위치를 조정한 후 준비 검사를 다시 확인한다. 기존 방식을 사용하려면 Drive와 미리보기를 종료한 후 기존 run_lattice.sh 및 run_drive.sh를 실행한다.

## MORAI 재시작 후 AV ExternalCtrl 정차 확인

기존 Drive가 종료된 상태에서 혼합 모드의 hold를 실행하고 MORAI에서 AV ExternalCtrl을 선택한다. 기존 5초 제동 절차를 재사용하며, accel=0과 brake=1만 발행하고 실제 정차 유지까지 확인한다. 기어와 제어 모드 변경 서비스는 호출하지 않는다. Drive와 같은 잠금을 사용하므로 동시에 실행되지 않는다.

```bash
bash tools/lidar_hybrid/run.sh hold
```

hold가 정상 종료하면 미리보기 및 drive5 절차를 사용한다. MORAI 재연결이 되지 않았으면 hold가 누락된 구독자나 차량 상태를 출력하며 제동 성공으로 처리하지 않는다.

## 저장 기록 재생

```bash
export PYTHONPATH=tools:tools/lidar_classes:tools/lidar_link:tools/lidar_range:tools/lidar_range_v2
export OPENBLAS_NUM_THREADS=1
python3 -B tools/lidar_hybrid/replay.py /tmp/porter_hybrid_replay.json
```

기존 프로그램과 실행 스크립트의 작업 전 사본은 validation/hybrid_01/backup에 있다. 후속 출발 정지 수정과 검증 결과는 validation/hybrid_02/RESULTS.md에 있다.

출발 검사와 점유 지연 관련 후속 변경 결과는 validation/hybrid_03/RESULTS.md에 있다.

공통 진입 변경과 재생 결과는 validation/hybrid_04/RESULTS.md에 있다.

세 클래스만 사용하는 경로 입력과 검증 결과는 validation/hybrid_07/RESULTS.md에 있다.

미분류 점유 제동 제거와 저장 기록 재생 결과는 validation/hybrid_08/RESULTS.md에 있다.
낮고 평평한 구조물의 차량 오분류 검증은 validation/hybrid_09/RESULTS.md에 있다.

도로변 구조물 오인식은 `check_measured.py`로 재생할 수 있다. 수정 전 사본은 `validation/hybrid_10/backup`에 있다.

## 충북대 경로 배경 지도

라바콘, NPC, 보행자를 배치하기 전에 아래 수집기를 켜고 MORAI에서 지도 경로를 수동 또는 기존 `object_status` 방식으로 주행한다. 수집기는 LiDAR와 TF만 구독한다. 도착하면 `Ctrl+C`로 종료한다.

```bash
bash tools/lidar_hybrid/survey.sh record validation/hybrid_11/campus_full
bash tools/lidar_hybrid/survey.sh build validation/hybrid_11/campus_full
```

수집 명령이 종료된 뒤 빌드 명령을 실행한다. 다른 회차를 수집할 때는 새 폴더를 사용한다. 기존 빈 경로에서 확인한 배경은 실행 중 갱신하지 않는다.

기존 Drive와 혼합 LiDAR 미리보기를 종료한 상태에서 아래 명령으로 배경 모드 미리보기를 켜 둔다. 다른 터미널에서 `bash tools/lidar_hybrid/run.sh drive5`로 5km/h 주행을 시작한다. 배경 지도를 만든 직후에는 빈 경로를 먼저 확인하고 다음 회차에 라바콘 등을 배치한다.

```bash
bash tools/lidar_hybrid/survey.sh preview validation/hybrid_11/campus_full/background.npz
```

현재는 저장 기록에서 만든 `validation/hybrid_11/campus_partial.npz`로 경로 일부를 확인할 수 있다. 지도에 수집된 위치와 방향에서만 배경을 비교한다. 배경과 일치하는 라벨 박스는 관측 점유로 바꾸며, 같은 군집에 섞인 새 점도 유지한다. 미관측 구간 및 센서 연속성 정지는 기존 검사에서 처리한다. 배경 모드를 끄려면 미리보기를 종료한 다음 일반 `run.sh preview`를 사용한다. 로그의 `background.mode`와 `background.new_unlabelled_clusters`에서 지도 적용과 새 점유를 확인할 수 있다.
