# Porter2 HDL32 발표 시연

저장소 루트에서 아래 명령 중 하나를 실행한다. 별도의 run_lidar.sh 창은 먼저 종료한다.

- 실시간 인식과 RViz를 함께 실행하려면 `bash tools/perception/demo.sh`를 사용한다. 이전에 검증한 UDP 4MiB 프로필을 사용한다. 커널 상한이 16MiB보다 작으면 sudo 인증을 요청한다. Ctrl+C 종료 후 원래 값으로 복구한다. 강제 종료 시 해당 실행의 validation/perception/live.*/restore에 기록된 값을 확인한다.
- sudo 없이 현재 커널 값으로 확인하려면 `bash tools/perception/demo.sh --current`를 사용한다. 버퍼가 작으면 손실이 발생할 수 있다.
- MORAI 없이 라바콘과 K5가 함께 있는 녹화 한 프레임을 RViz에 반복 표시하려면 `bash tools/perception/replay.sh`를 실행한다. ROS_DOMAIN_ID 87과 localhost를 사용한다. 실시간 주행 영상은 아니다.
- `python3 -B tools/perception/check.py`로 저장된 네 장면과 평지, ±10% 합성 경사면을 검사한다.

## 화면과 데이터

주황색 cone?와 녹색 vehicle?는 크기 기반 후보이며 파란색은 그 외 장애물이다. 거리 표시는 센서 원점에서 관측한 점군 박스 중심까지의 평면 거리다. 번호는 프레임마다 바뀐다. 장애물 추적이나 회피 제어를 하지 않는다.
기존 뷰어가 원본 /map 라벨과 장착 TF를 확인하고 porter_hdl32 프레임을 만든다. 검출기는 /lidar/points 원본만 입력받아 /porter2/lidar/boxes에 MarkerArray를 발행한다. /object_status는 score.py의 비교용이다. 기존 Lattice와 Drive에 입력을 보내지 않는다.

센서 좌표 x 전방, y 좌측, z 위쪽 기준이다. ROI는 x [-10,32), y [-10,10), z (-5,2.5)m이다. x (-4.65,1.15), |y| < 1.19m를 차체로 제외한다. 1m 저점 격자와 국소 중앙값, 경사 제한으로 노면을 추정해 17cm 이상 점을 남긴다. 8cm 평면 점유 격자로 축소하고 연결된 영역별 원본 점에서 회전 사각형과 높이를 계산한다. 보이는 면만 반영되므로 가림이 있는 차량의 크기와 중심은 편향될 수 있다. 박스의 실제 크기를 제어 입력으로 사용하지 않는다.

## 검증

실시간 시연 중 별도 터미널에서 다음을 실행한다.

```bash
source /opt/ros/humble/setup.bash
source ~/morai_ws/install/setup.bash
export PYTHONPATH="$PWD/tools:$PWD/map_tools:$PYTHONPATH"
python3 -B tools/perception/verify.py 12
```

verify는 제어 명령을 발행하지 않는다. GPS 투영 결과와 GNSS 장착점, base_link와 ego, LiDAR 시각과 TF 시각, 출력 주기와 호스트 UDP 오류를 비교한다. 별도 control_check.sh는 실제 /ctrl_cmd를 발행하므로 전용 정차 시험에서만 사용한다. npc_test.py는 특정 정차 위치에서만 임시 시험차를 생성한다. 더 먼 거리의 과거 센서 비교는 replay.py이며 현재 32채널 결과와 구별한다.

validation/perception/score.txt는 동일한 정지 장면의 측정이다. 객체별 최소 평면 거리로 매칭하며 라바콘 0.5m, K5 2m 이내다. 전체 정밀도나 주행 중 재현율을 의미하지 않는다. motion.txt는 일시 정지를 해제한 구간이고 control.Ww3ZDM/summary는 별도 정차 제어 시험이다. live.kDl2Vm/boxes.jsonl의 stamp 1797262136 이상 1797262146 미만을 이동 구간의 수신 통계로 사용했다. 이 시험에서는 sudo 인증을 사용할 수 없어 커널 상한은 212992였다.
