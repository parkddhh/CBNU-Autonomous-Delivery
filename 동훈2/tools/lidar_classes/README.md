# MORAI 32채널 LiDAR 분류 실험

저장소 루트에서 `bash tools/lidar_classes/view.sh`로 실행하고 Ctrl+C로 종료한다. MORAI의 /lidar/points만 구독한다. /porter2/classes/points와 /porter2/classes/boxes는 센서 좌표계 시각화 전용이다. 주행 입력으로 사용하지 않는다. 주황은 Cone, 빨강은 Pedestrian, 파랑은 Vehicle, 회색은 Other다. 물음표는 220개 트리 중 최다 득표율이 70% 미만임을 뜻한다. 이 수치는 보정된 확률이 아니다. 모든 검출 박스를 유지하며 Other와 불확실한 박스도 점유 후보로 취급해야 한다.

## 저장 데이터만으로 재현

다음 명령은 기존 모델을 덮어쓰지 않는다. capture.py는 이 절차에서 실행하지 않는다.

```bash
out=$(mktemp -d validation/rebuild.XXXXXXXX)
OPENBLAS_NUM_THREADS=1 python3 -B tools/lidar_classes/dataset.py "$out/cache" \
  validation/ped_{train.5ygttn90,train.v0cohq6y,test.fv393ksg,test.1cx1glqr} \
  validation/classes_{train._za4ban0,train.4yv25cwy,test.vvic1r9r,test.xgxk16do} \
  v4YGJ2 rvMD9G Xu8GjM RGbtC2 C6mjHj qUThG3 2TGf5n
python3 -B tools/lidar_classes/fit.py "$out/cache" "$out/model"
```

## 평가 범위

최종 모델과 지표는 validation/classes_model_02에 저장했다. report.json에 모델명과 세션 분할이 있다. 기존 40건은 별도 비교용이며 모델 종류가 확인되지 않아 주 검증에서 제외했다. 시각 동기화 허용 오차는 50 ms다. 박스와 정답 중심의 수평 거리 기준은 Cone 0.5 m, Pedestrian 0.65 m, Vehicle 2.5 m다. 일대일 대응에 실패한 경우 미검출로 집계했다. 같은 배치의 연속 프레임이 포함되어 독립 시행 횟수와 다르다.

Other는 기록된 라바콘 위치에서 5 m 이상 떨어진 주변 클러스터를 이용한 약한 라벨이다. 구조물 종류별 정답은 없다. 과거 6bPEwI의 ID 15 주변에는 원시 점군이 없어 보관된 박스의 기하 특징 6개만 사용하고 나머지는 학습 중앙값으로 대체했다. Other 검증은 별도 C6mjHj 세션에서 학습 위치 등과 8 m 넘게 떨어진 박스를 사용했다. 새로 배치한 객체가 있는 세션의 미대응 박스를 모두 Other로 가정하지 않았다. 따라서 Precision은 평가 표본 기준이다. 모든 배경 오탐을 측정한 값으로 해석하지 않는다.

timing.json은 저장 프레임 96개에서 검출, 특징 추출, 분류, 마커 생성 및 직렬화를 측정한 결과다. 디스크 읽기, DDS, 점군 재발행 및 RViz 렌더링은 제외한다.
