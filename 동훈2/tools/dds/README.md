# MORAI LiDAR 수신 설정 선택

저장소 루트에서 실행한다. MORAI와 자율주행 노드는 기존 방식대로 시작한다.
옵션은 실행한 프로세스 트리에 한정된다. 최적화 모드에서만 호스트 전체의
net.core.rmem_max 상한이 16MiB보다 낮으면 sudo로 일시적으로 올린다.
기본 소켓 크기와 영구 설정은 변경하지 않는다. 별도 실험과 동시에 실행하지 않는다.

| 목적 | 명령 |
|---|---|
| 기존 뷰어 | `tools/dds/run.sh original view` |
| 최적화 뷰어 | `tools/dds/run.sh optimized view` |
| 기본 C++ 수신 진단 | `tools/dds/run.sh original probe 65` |
| 최적화 C++ 수신 진단 | `tools/dds/run.sh optimized probe 305` |

뷰어는 기존 run_lidar.sh를 호출한다. 기존 뷰어에는 자체 SHM 설정이 있으므로
기본 C++ 노드 측정과 구분한다. 모든 수치 검증은 원본 /lidar/points C++ 구독 기준이다.
기존 뷰어와 RViz 동시 성능은 별도로 검증해야 한다.
선택 설정은 selected.conf와 udp4.xml이다. 커널 상한과 개별 DDS 요청 크기는 독립적이다.
Ctrl+C로 종료하면 실행 전 상한을 복구한다. 종료 시 인증이 만료됐다면 터미널에 다시 인증한다.
강제 종료 시 validation/dds/restore.* 중 해당 실행의 백업값을 확인해 수동 복구한다.
이번 실험 전 값은 `sudo sysctl -w net.core.rmem_max=212992`로 복구할 수 있다.
`sysctl net.core.rmem_max net.core.rmem_default`로 확인한다.
기존 실행 스크립트는 복사해 덮어쓸 필요가 없다.

## 측정 결과 재분석

```bash
python3 tools/dds/summary.py
python3 tools/dds/timing.py long_udp4 control_udp4
python3 tools/lidar_probe/report.py validation/dds/long_udp4/data
```

각 실험 폴더의 before, live, after에 커널, UDP 통계, 매핑, 소켓을 기록했다.
ss skmem의 rb는 Linux가 소켓 회계용으로 표시한 크기다. UDP 오류는 호스트 전체 집계다.
display.ns는 Simulator 창 XDamage 이벤트 시각이다. 내부 엔진 FPS와 구별한다.
monitor.csv는 ego 위치, /ctrl_cmd, /goal_drive/control_preview, /lattice/stop 수신 시각이다.
관측 시작 전의 기본 구간과 SHM 8MiB 초반은 위치 및 화면 갱신 표본이 없다.

## 실험 전용 도구

test.sh, kernel.sh, udp-test.sh, control.sh는 이번 실험용이다. 기존 결과 폴더가 있으면
덮어쓰지 않는다. 재실험 시 별도 작업 사본에서 validation/dds를 새로 준비하고
tools/lidar_probe/README.md대로 /tmp/porter_probe/probe를 빌드한다.
fps.py와 observe.py를 실행해 display.ns와 monitor.csv를 기록한다.
test.sh original shm8 shm16 shm32 udp를 실행한 뒤 kernel.sh를 별도 터미널에서 실행한다.
새로 생성된 validation/dds/kernel.XXXXXX 경로를 udp-test.sh의 인자로 전달한다.
VERIFY=1은 305초 검증 후 실제 시뮬레이터 제어 토픽을 발행하므로 정차 상태의
전용 MORAI 환경에서만 사용한다. 기존 제어 노드가 없는지 확인한다.
kernel.sh는 기본값 212992에서만 작동하며 대기 시간 초과 시 복구한다.
