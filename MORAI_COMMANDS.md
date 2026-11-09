# MORAI 235008 주행 코드 복구 — 최신

2026-11-10최신:235008원본+오르막미래객체고도필터수정(생산morai_left_lattice.py1파일). revision539ef042... . 앞쪽cone를현재ego.z로제외하던오류를해당station의MGeo도로z기준으로수정. 원래STOP기록재생및기존제어모형회피복귀도착통과/실MORAI재주행미확인. Manual/P정차·Pause해제후switch_to_MORAI_235008.sh --stop-only→CLEANUP COMPLETE→기존4줄map/rviz-lattice/lattice/drive. 원본경로/PPPID변경없음. 상세validation/committed_stop_20261110/README.md.

이전노드정리만: `bash /home/a/switch_to_MORAI_235008.sh --stop-only`. Manual/P정차·Pause해제후실행. SIGINT/TERM후에도남는정확프로젝트PID는fresh정차를재확인하고PIDbirth/경로재검증후SIGKILL. MORAI시뮬레이터/센서는대상제외. CLEANUP COMPLETE후지도/rviz-lattice/lattice/drive4줄을각각실행. 옵션없는전환기는새창을자동실행하므로4줄을중복실행하지말것.

실행노드교체명령: `bash /home/a/switch_to_MORAI_235008.sh`. 호스트Manual/P정차·Pause해제후실행. 이전노드종료/발행자0확인→원본지도/RViz/lattice실행→새지도목적지선택후원본drive실행→노드각1개/revision일치확인. SWITCH COMPLETE를실호스트에서보기전에는노드교체완료가아님. 임시검증노드는제어발행없고종료시사라짐. 원본핵심코드는변경하지않음.

# 235008 의과대학 주행 코드 복구

복구 기준: /home/a/morai_ws/recordings/diagnosis_20261109_235008_727415
기록의 Lattice revision과 복원 파일의 fingerprint가 정확히 일치:
eb7c0fadfd8930e3effd9f1c8cb5514fb0c6a250d119ee6feac5a1f4fad03c3a

기록: offset2.50m AVOID_LEFT→RETURN→ARRIVED, 목적지 의과대학(279.6921185830763,262.2549061580622). 2026-11-09 23:51:57 도착 상태 발행.
당시 23:39:46 안내 명령은 lattice(--planning-mode demo)였다. 실행중 argv는 기록되지 않았으므로 이 명령 선택은 당시 안내와 실제 상태 기록에 근거한다. 새 lane-lattice 시험모드와 혼동하지 않는다. 동적 센서 성공 버전으로 이 기록을 재분류하지 않는다.

활성 tools 두 폴더, 지도 데이터, routes, run_map.sh를 일치 저장본으로 교체. 이후 추가 파일은 현재 tools 폴더에 남기지 않고 previous_active에 백업했다. 원본 ROS 메시지 패키지, MORAI 네트워크/센서 설정, 원본 recordings와 saved_places는 변경하지 않았다. 시작 버튼 없는 당시 GUI/기존PPPID/진입회피복귀 구조다. active121개 파일의 SHA256 검증 및 복구사본74개 검사 통과.

파일 복구와 실행중 노드 교체는 다르다. 여기서 호스트 ROS 노드/차량을 조작하거나 새 제어기를 시작하지 않았다. 사용자 호스트에서 먼저 Manual/P 정차, 기존 지도/RViz/drive/lattice 종료 후 아래4개를 별도터미널에서 실행한다. 새GPS 반영 후 목적지선택. Keyboard에서D선택→ExternalCtrl전환,Pause해제. 기존노드가남으면 코드revision/중복검사로정지할수있다.

bash /home/a/MORAI_Map_15_Points/run_map.sh
bash /home/a/morai_ws/tools/resume_morai.sh rviz-lattice
bash /home/a/morai_ws/tools/resume_morai.sh lattice
bash /home/a/morai_ws/tools/resume_morai.sh drive

복구 이전 활성 코드 백업: /home/a/MORAI_Restore_235008/20261110_070018_678206/previous_active
