# 32채널 LiDAR 수신 진단

저장소 루트에서 ROS 2 Humble 환경과 python3-psutil, nvidia-smi를 사용한다.
MORAI 설정은 그대로 두고 새 출력 디렉터리를 지정한다.

```bash
source /opt/ros/humble/setup.bash
cmake -S tools/lidar_probe -B /tmp/porter_probe -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/porter_probe
python3 tools/lidar_probe/record.py /tmp/porter_probe/probe /tmp/lidar_default 60
FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/tools/lidar_probe/udp.xml" python3 tools/lidar_probe/record.py /tmp/porter_probe/probe /tmp/lidar_udp 45
python3 tools/lidar_probe/report.py /tmp/lidar_default /tmp/lidar_udp
```

구독은 /lidar/points, BEST_EFFORT, VOLATILE, KEEP_LAST 16이다.
UDP 비교는 Fast DDS 진단 프로세스에만 적용한다. 요청한 버퍼 크기는 커널 한도를 따른다.
frames.csv의 시간은 ns 단위다. mono는 콜백 진입 시각이고 wall은 시스템 시각이다.
stamp는 header.stamp, source와 received는 RMW 시각이다. 지연 비교는 동일 시스템 시계 기준에서만 유효하다.
동일 GID의 첫 수신부터 마지막 수신까지 순번 증가량을 source 경과 시간으로 나눠 발행률을 추정한다.
첫 프레임 이전과 마지막 이후의 손실은 제외한다. consecutive는 순번 차이가 1인 구간이다.
rxseq가 UINT64_MAX이면 수신 순번 미지원이다. 분석에는 발행 순번 seq를 쓴다.
resources.csv는 약 1초마다 기록하며 mono로 대응시킨다. RAM과 swap은 byte, VRAM은 MiB,
전체 CPU와 GPU는 %, 프로세스 CPU는 논리 코어 하나를 100%로 표시한다.
