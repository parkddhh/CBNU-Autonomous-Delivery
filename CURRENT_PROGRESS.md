# MORAI 작업 재개 기록 — 2026-11-09

## 2026-11-10 073436 생성후STOP 원인수정 (최신)

실제입력재생으로Committed left path blocked원인확정:66.55초ego.z13.255/cone5.z16.402(차3.147m)라높이필터에서cone5제외,71.98초ego.z13.405로차2.997m가되어포함/기존경로와충돌. k.0777<limit.2716으로곡률문제아님. morai_left_lattice.convert_objects의높이기준을현재ego가아닌장애물station MGeo도로z로수정. 거리100m/기존고도층제외임계/충돌검사유지. 생산1파일/회귀시험1파일수정. 70검사통과,생산입력재생offset2.5/동일정지시점AVOID/충돌0,기록경로+정적배치기존PPPID+bicycle모형AVOID_RETURN_FOLLOW_ARRIVED통과(163.8s/오차.1234m). 실MORAI재주행미확인. 검증validation/committed_stop_20261110/README.md. 원본source/유지,currentbundle runtime/에패치본. 전환기는runtime_patch_manifest검증으로새revision539ef042..허용,기존eb7원본과같다고말하지말것. 정차후switch --stop-only후4줄재시작필요.

## 2026-11-10 전환기 잔존프로세스 정리 보완 (최신)

사용자 Old processes remain 오류보고. 정차재확인후정확한잔존PID+birth+script에만SIGKILL단계추가,잔존시상세PID출력/새노드미기동. 사용자4줄요청으로 --stop-only 옵션추가:정리후CLEANUP COMPLETE만출력하고기동안함. 이후원본4줄map/rviz-lattice/lattice/drive를별도실행. 기본옵션은기존자동기동유지라수동4줄과중복실행금지. 전환기검사3통과(실PID재사용강제종료거부포함),실호스트재시도미확인. 원본planner/controller미변경.

## 2026-11-10 성공당시 실행노드 교체 명령 (최신)

사용자가파일뿐아니라실행노드교체요청. 호스트전환기 /home/a/switch_to_MORAI_235008.sh 및 MORAI_Restore_235008/switch_nodes.py 준비. fresh정차1초+discovery3초,프로젝트정확경로/uid/PIDbirth확인후SIGINT(필요시정차중SIGTERM),기존publisher잔존시중단. 새원본map/RViz/lattice기동,목적지선택후원본drive기동,원본3노드각1/토픽publisher각1/revisioneb7c..연속1초확인후에만SWITCH COMPLETE. 임시검증노드는제어발행없음. 원본121파일hash검사유지/전환기검사2통과. 실제호스트접근AF_INET차단으로실노드종료재시작수행못함. 기존노드교체가이미끝났다고말하지말것. 원본핵심코드는변경하지않음.

## 2026-11-10 235008 실주행 기준 전체 활성 코드 교체 (최신)

사용자가 diagnosis_20261109_235008_727415 기준으로 모든활성코드교체 명시요청. MORAI_Lane_Request_Version의fingerprint를직접계산하여기록eb7c0fad...와정확히일치확인(이전에는이전체fingerprint대조를놓쳤음). 활성ws/tools,ws/maps/chungbuk_uni,지도프로젝트tools/routes/run_map을해당저장본으로교체. 121파일hash검증/사전74검사통과. 후속추가파일은활성tools에서빠져백업에만남음.4개실행명령은map/rviz-lattice/lattice/drive. 당시23:39안내는lattice(demo),runtimeargv직접기록없음;새lane-lattice로바꾸어안내하지말것. 코드revision일치는planner소스입증이며다른모듈/네트워크전체런타임이미지는아님. GUI버튼없음. 호스트실행노드/차량미조작,반드시정차후기존4프로그램종료/재실행해야적용. 상세RESTORED_235008.md,원본기록과목적지보존. 복구이전백업 /home/a/MORAI_Restore_235008/20261110_070018_678206/previous_active. 현재MORAI_COMMANDS가최신실행법이며아래동적실험/새RViz/camera-view/조기정지/종료패치설명은이전기록이다.

## 2026-11-10 ROS 종료변환예외/STALE 진단 (최신)

062712기록출발차단STALE_LATTICE,실행revision156927..vs현재37d37c2..불일치확인. 종료중typedtake Python변환오류발생(실패topic불명/타입명불일치근거없음). ros_stop_signal.py를drive/진단기에적용SIGINT/TERM플래그종료,receive중KeyboardInterrupt방지,finally1초brake유지. 진단기런타임오류를NOT STARTED로오표시하던것정정/full traceback저장/실패executor재진입없음/출발전revision검사추가. 36검사및후속8검사통과,실DDS종료재현미확인. PID/lattice알고리즘수정없음. 사용자호스트정차후oldlane-lattice/drive둘다재시작해야불일치해소. 보고서validation/ros_shutdown_20261110/README.md,백업morai_ws/backups/ros_shutdown_20261110.

## 2026-11-10 조기정지 변경 취소/실제 회피 기록 재확인 (최신)

사용자지적:회피생성실패를3m조기정지로해결한것처럼안내하지말것. left_lattice.py를early_avoidance전백업으로복원,추가early테스트2개는실험백업으로이동. 실행중노드는호스트재시작전까지이전코드일수있음. 전체events조사에서11/10 AVOID_LEFT/RETURN기록없음;11/09 23:44/23:50에는실제2.0/2.5m회피및복귀/도착발행있음. revision eb7c0fa...,센서토픽발행없음. 이것만으로사용자가지칭한성공실행모드를단정하거나고정모드로바꾸지말것. before_lane백업fingerprint718778..와달라정확히같은소스라고보장못함. 최신06:08기록명령brake1/actual0도여전. 기존032423raw좌표(191,327/cone210,314)와최신05:55(cone72,87)현장은다르므로원본으로현재관측누락을확정못함. 같은032423재녹화요청금지;현재장면raw가필요할경우새위치임을명시하고record_sensor_calibration.sh로수집. camera-view/RViz분리는유지. 현재실회피미해결임을정확히설명.

## 2026-11-10 조기 회피/접근 공간 확보 (최신)

left_lattice.py: adaptive진입완료를기존차체충돌여유보다추가3m앞당기고현재station부터시작하는전체진입거리후보추가. 마지막장애물후복귀구조유지. 경계대기APPROACH는최소장애물offset의동역학진입거리+3m를추가로남겨정지/3kmh상한. 정상GPS속도/고정demo/PPPID유지. 119검사및최종정책후속통과,1/3개cone모형조기진입/회피복귀통과. straightcone55m예제APPROACH경로끝51→40m,속도5→3kmh,15m앞준비STOP. 실센서회피는여전히미완료/조기진입이옆차로인식을보장하지않음. 실주행미검증. 보고서validation/early_avoidance_20261110/README.md,백업morai_ws/backups/early_avoidance_20261110. 반영lattice/drive둘다재시작.

## 2026-11-10 RViz 일반/회피 설정 파일 분리 (최신)

사용자요청으로 새 morai_map_only.rviz(전체MGeo/GPS/목적지/GlobalPath, lattice표시제외)와 morai_avoidance.rviz(실제후보/선택/장애물/관측차선/debug,차량주변시점) 생성. resume rviz는map_only,rviz-lattice는avoidance 파일실행. 이전두파일은보존. 일반/회피창별도동시실행가능. planner/control변경없음, YAML토픽확인/쉘구문통과. 뷰어만재시작하면됨. 백업morai_ws/backups/rviz_split_20261110. 회피후보0이면미생성상태표시,합성검증그림을실행경로처럼발행하지않음. 현환경DISPLAY접근제한으로실창직접표시미확인.

## 2026-11-10 실시간 카메라/외측선IPM 진단 (최신)

사용자요청으로 resume_morai.sh camera-view 추가. morai_camera_view.py가raw카메라와실검출/IPM화면제공,동일취득stamp만겹침32장buffer/취득·수신나이/stale표시/s키저장. sensor_road_ros는구독있을때geometry JSON만발행,그리기는뷰어프로세스. camera_lane_corridor의좁은ROI를측정plane/calibratedhorizon의수평전체시야로변경,실제paint재검색을fit허용잔차(~12px)와일치. 실032423첫프레임반대외측선32점5.33m→64점26.45m. 그러나최종134재생은유효1/후보0:외측profile거부132/연속span부족1,유효1도차체미포함. 이전33유효보다기하통과감소해전체인식개선/실회피성공이라말하지말것. 검출픽셀확보와전체metricprofile분류는별개이며후자는미완료. 관측공백은연속실측영역교집합으로만표시/사용. 행추적보간/기하점프분할은개선없어되돌림.120검사통과,PPPID/제어/회피복귀코드바이트동일. 백업morai_ws/backups/camera_debug_20261110. 보고서validation/camera_debug_20261110/README.md,실영상검출예actual_recorded_detection.png. lattice/drive재시작필수,뷰어는camera-view한줄. GUI/DDS직접화면미검증. 새raw재요청없이032423재사용함.

## 2026-11-10 최소 필요 offset 근처 검색 (최신)

사용자요청으로 adaptive_road 왼쪽후보를최소필요량부터0.1m간격/최대0.3m범위4개로축소. left_lattice.py만생산수정,차폭/실제cone크기/장착보정/안전여유/중앙선하한/관측상한/차체충돌/곡률검사유지. 넓은합성차로후보2.201/2.718/3.234/3.751→2.201/2.301/2.401/2.501m.1/3개cone모형회피복귀통과,57검사통과,고정3조건동일/PPPID바이트동일. 실외측선미관측으로후보0인문제는별개로여전히미해결;이번수정으로실회피성공이라말하지말것. 보고서validation/compact_offsets_20261110/README.md,백업morai_ws/backups/compact_offsets_20261110. lane-lattice/drive/RViz 정차후재시작필요.

## 2026-11-10 차선 동적 회피/부분 관측 시각화 후속 (최신)

사용자 요구로 기존 경로생성/복귀/PP/PID 유지 점검. 최신050542 실기록 장애물4.71m/brake_actual1/speed0, 반대외측차선 미확보로 STOP 확인(이전 제어무응답과 다름). camera_lane_corridor 투영 배치화/이력 bin정렬로 동일geometry 반복연산 축소. sensor_road_ros에서 완전한 도로영역 실패해도 실제 부분차선 /lattice/lane_observations 발행, RViz에 표시. 미관측 공백 연결없음/0.5초수명. 경로생성기left_lattice/PP/PID/제어노드/실보정설정은 백업과동일.113검사통과,기존고정3조건동일,합성1/3개cone모형회피복귀offset2.201m/오차.109m. 기존raw032423단독134재생33유효/회피후보0: 실센서회피 여전히 미완료. 기존raw를 다시 요청하지말것. 확인되지 않은 IPM verified false와 반대차로폭은 그대로. 보고서 validation/lane_visual_followup_20261110/README.md 및 합성그림 model/model_avoidance.png. 백업 /home/a/morai_ws/backups/lane_visual_followup_20261110. 반영은 정차후 lane-lattice/drive/RViz모두재시작, GUI는버튼전복원본 유지. 고정lattice로 바꿔안내하지말것.

## 2026-11-10 ExternalCtrl 진입 및 실제 회피선 표시 후속 (최신)

validation/external_entry_20261110/README.md 참조. FeedbackGuard의 시작 전 actual accel>.05 오류가 복구불가로 고정되던 조건 수정. 실제 brake>=.8/accel<=.05/speed<.15 연속.4초 후에만 복귀; 주행 중 제어상실 래치 유지. 최근045110/045319/045516은 명령 brake1/실제0이므로 연결 문제 해결/실주행 성공은 미확인. 045319에는 경로6.44m 불일치도 존재. RViz에 실제 selected_path/candidates/objects 명시추가, 글자 확대 및 후보0 명시. 진단기에 endpoint type/QoS 기록 추가. PID/PP/경로기하/기어/네트워크 변경없음. 37검사 통과, RViz YAML확인. 두 노드+RViz 정차 후 재시작 필요. 백업 backups/external_entry_20261110. 직전 일본어 진행문은 잘못된 언어 출력이며 본 기록이 한국어 설명이다.

## 2026-11-10 RViz 장애물 가시화 수정 (최신)

043613 기록 초기 ego(-5.95,4.09), 객체(약85..108,125..173): 제어100m필터와 근거리시점 때문에 장애물 표시 제외. planner 입력과 별도로 fresh MORAI raw 객체를 /lattice/scene에 평면화 표시(원크기 박스,2m표시링,ID/거리). 링은 충돌크기가 아닌 표시도움. 차량/객체 bounding box 중앙 lattice_view, RViz Scale3/Grid10m, 상태글자 확대 및 후보0 항상 명시. 실제 후보/선택선은 기존 결과만 표시. planning/PID 변경없음. morai_left_lattice.py와 lattice_debug_view.py 변경으로 fingerprint가 바뀌므로 정차 후 lattice와 drive 모두 재시작, RViz 저장하지 말고 재실행. 시각화4검사/컴파일 통과, 실제화면 재확인 미완. 백업 /home/a/morai_ws/backups/visualization_20261110. 동적 모드는 lane-lattice 유지.

## 2026-11-10 실행 모드 정정 / 브레이크 시험 취소

사용자가 오르막 제동 작업을 취소함. brake_probe에서 변경한 morai_goal_drive.py/morai_drive_diagnose.py/resume_morai.sh는 작업 전 백업으로 복원. 시험 소스는 backups/cancelled_brake_probe_20261110에 보존, 추가 시험 3개 제거. 이전 안내의 lane-lattice를 고정 성공모드와 혼동한 것을 정정. 01:27 기록 고정 후보1.5/2/2.5/3m curvature STOP, 04:29 기록 센서 freshness 오류와 APPROACH/local_path101점 확인. 사용자가 원하는 기존 고정 모드는 resume lattice + 전체지도 rviz. 실제 노드/차량 상태는 현재 sandbox에서 접근 불가, 성공 재현 미확인.

## 2026-11-10 오르막 제동 1·2단계 (최신)

현재 설치 파일은 복원된 GUI 버튼 전 버전임을 확인. 사용자 요청으로 PID/HILL_START/GUI 통합은 실제 제동 결과 전까지 보류. 기존 GoalDrive에 --brake-test 추가, resume_morai.sh brake-test로 같은 노드가 경로 없이 accel0/brake1/steer0만 발행. 자동 기어/모드 변경 없음. 기존 발행자 거부 및 시험 중 중복 발견 시 발행 중단. recorder가 실제 pedal/speed/position 및 endpoint/service를 저장하고 brake_observations.json은 성공 판정 없이 관측만 기록. 36개 검사 통과, goal_control 해시 동일. AF_INET errno1로 실 MORAI 검증 불가. 평지 제동 확인 후 언덕 시험; Manual/P 정차 후 Ctrl+C. validation/brake_probe_20261110/README.md 참조. 백업 /home/a/morai_ws/backups/brake_probe_20261110. 기존 drive는 자동 출발 가능한 복원 버전이므로 이번 시험과 함께 실행하지 않는다.

## 2026-11-10 사용자 지정 차선 동적 요청 당시 버전 재구성 (최신)

사용자는 해당 요청 당시 실제 주행 성공을 보고하고 그 환경의 코드를 요청했다. /home/a/MORAI_Lane_Request_Version 및 ZIP 생성. left_lattice/camera_lane_corridor/sensor_road_ros/camera_lane_trial_config 4개 해시가 당시 model_report source_sha256과 일치. 제어기/PP/PID/ROS lattice는 GUI 추가 직전 백업, 진단실행기는 before_lane 원본, resume은 GUI옵션 도입전 원본. 핵심77개 검사 통과. /home/a/morai_ws/tools/restore_lane_request_version.sh 준비했으며 실제 복원/노드 재시작은 아직 수행하지 않았다. 정차확인 실패 시 덮어쓰지 않고 현재코드/지도 백업 후 복원한다. 고정 lattice와 당시 새 lane-lattice를 구분하고 둘을 동시에 실행하지 않는다. MORAI 런타임 mode/network/장애물 배치는 복구 이미지가 아니며 브레이크미적용 해결을 보장하지 않는다. GUI출발버튼 없음.

## 2026-11-10 출발 실패 재검증 — 미완료 (최신)

validation/departure_followup_20261110/README.md 먼저 확인. 최근접cone6.89m는 경로 옆이며 실제 경로 충돌은 약56m부터다. 약82m 굽은 구간의 offset 곡률 실패. 그룹 분리 실험은 첫 회피 뒤 다음 회피 실패로 폐기했고 생산 알고리즘에 반영하지 않았다. 실제기록 STOP 유지. 보수적인 SAT 사전제외만 결과 동일성/무작위 전수SAT 비교 후 추가했다. 실제 AF_INET 소켓 errno1 차단을 재확인했으며 호스트 DDS/실EventCmd/자동출발 미검증이다. 완성본으로 전달하지 않는다. Trial 네트워크는 미적용 유지.

## 2026-11-10 출발 조건 진단 후속 (최신)

validation/departure_20261110/README.md 참고. 최근 기록 lattice 발행자는 있지만 local_path95개 전부0점, 평균2.26Hz/최대간격1.384초. 실제 기록 재생은 근접cone6.891m, 모든 후보 curvature STOP. 기존 STALE의 코드누락/불일치/지연을 구분하고 0.5초 제한 유지. GUI에 모든 독립 차단 원인을 보존해 표시한다. EventCmd는 실제 graph 이름/타입/스키마와 서버준비를 검사하며 기본명만으로 부재를 단정하지 않는다. mode/gear ACK와 실제 brake 조건 유지.
원본 NetworkInfo의 EventCmd commType3/native명 오류 가능성 발견. 별도 EventCmd_ROS2_Trial 프로필만 생성했으며 미적용·미검증. audit-start는 실제 호스트에서 전체 서비스와 경로 갱신을 수동적으로 기록한다. 현재 DDS 접근 제한으로 실서비스/자동출발 미확인.
Lattice 계산 순서/동일 샘플 캐시 최적화 후 실제 기록의 모든 결과와 후보가 백업과 정확히 동일, 오프라인1.251→0.507초(10Hz 보장 아님). runtime235, 최종세션40(중복), map16 통과. PP/PID 변경 없음. 백업 backups/departure_diagnostics_20261110_013451. 코드 반영은 정차 확인 reset-control 후 지도 재실행; 곡률 정지는 여전히 남아 있어 무조건 출발시키지 않는다.

## 2026-11-10 /ctrl_cmd 발행자 후속 (최신)

validation/ctrl_publisher_20261110/README.md 참고. 최근01:10~01:14 graph는 발행자1개이고 GUI 대기 제어기 로그가 있다. 기존 터미널 drive wrapper가 이를 무조건 거부하던 것을 실제 endpoint 소유자+신선한 GUI 프로토콜 확인 후 재사용하도록 수정했다. 진짜2개/알 수 없는 소유자/신선하지 않은 상태는 계속 거부한다. 새 GoalDrive에 Domain별 flock을 추가하여 DDS 발견 전 동시 실행을 막는다.
`resume_morai.sh reset-control`은 stop 요청→신선한 정차0.5초 확인→정확한 ws drive/lattice 프로세스에만 SIGINT하는 호스트용 정리 명령이다. 현재 환경에서 직접 정리는 못했다. 완료 후 기존 지도 창을 닫고 지정 run_map.sh 재실행, 확인→시작. 로그의 STALE_LATTICE도 버전 검사를 우회하지 않고 재시작으로 해소한다. 관련42개 검사 및 컴파일/셸 구문 통과. 백업 backups/ctrl_publisher_20261110_011811.

## 2026-11-10 지도 GUI 시작·정지 (최신)

`validation/gui_autonomy_20261110/README.md` 먼저 확인. 실행은 기존 `bash /home/a/MORAI_Map_15_Points/run_map.sh` 유지.
실제 GUI는 이 프로젝트 tools/morai_map_window.py이며 ws/tools 사본이 아니다. Full map/GPS → 도착지15개+[확인] → [자율주행 시작]/[자율주행 정지]+상태의 세 줄로 배치했다. 기존 폰트/지도/목적지 콜백 유지.
새 map coordinator(campus_autonomy.py)와 runtime autonomy_session.py가 ROS String JSON 토픽으로 prepare→ready→run/stop을 수행한다. 목적지 확인은 출발·프로세스 실행을 하지 않는다. 시작 시 실제 최신 GPS로 경로를 갱신하고, 없는 고정 lattice/GUI 대기 drive만1회 실행/기존 새 노드는 재사용한다.
GoalDrive의 --drive 기본값도 GUI 승인 전 브레이크 대기로 변경했다. 예전 CLI 즉시 동작은 명시적 --auto-start뿐이며, 해당 구형/비프로토콜 제어기가 있으면 지도에서 목적지 변경·출발을 거부한다.
같은 경로라도 GoalControl 새 인스턴스와 Lattice 진행/회피 상태를 초기화하고 새 경로/local_path timestamp ACK, 입력/코드 revision/단일 publisher, EventCmd 모드3/기어4 및 실제 브레이크/정지를 확인한다. EventCmd 서비스가 없으면 모드·기어를 가정하지 않고 오류로 정지한다. ego 메시지에는 gear/mode 필드가 없다.
정지 확인 후 대기, 기존 도착 정차/래치 유지, 중복 시작/늦은 run 거부, GUI lease0.7초 손실 시 브레이크. GUI 종료 뒤 백엔드는 브레이크 대기로 남아 재사용 가능하다.
추가 분석: 최신002644/002755는 lattice FOLLOW인데 brake1→actual brake0으로 Command not applied가 래치된 것이 직접 원인이다. PID/인덱스 오류라고 단정하지 않는다. 최초 Manual/Pause 대기 중 검증 오탐을 막고 모드 ACK 뒤 검증한다. 실제 주행 중 안전 fault는 유지한다.
백업 backups/gui_autonomy_20261110_004411. goal_control.py/left_lattice.py 알고리즘 해시 동일. runtime217개, map26개, 최종세션32개 검사 통과(중복 합산 금지). 실제 화면은 DISPLAY:1 연결 실패, 실 ROS/MORAI 연결은 DDS 제한으로 미검증.

## 카메라 차선 기반 동적 Lattice 구현 (최신)

`/home/a/morai_ws/tools/LANE_DYNAMIC_PROGRESS.md`와 `validation/lane_dynamic_20261109/`를 먼저 확인한다.
백업은 `/home/a/morai_ws/backups/before_lane_dynamic_20261109_230740`.
새 `lane-lattice` 명령/`camera_lane_trial_config.json`을 추가했고 기존 `lattice`/`sensor-lattice` 명령은 보존했다.
카메라 흰색·노란색 다중 차선 → IPM → Global Path 기준 현재/반대 차로 관측 영역 → 최소 동적 offset → 기존 quintic 진입/유지/복귀 순서다. 중앙선을 도로 외곽으로 쓰지 않고 반대 차로 폭을 복사하지 않는다.
연석 관측은 새 모드의 필수 조건이 아니다. LiDAR 지면 실패 때 독립 보정 plane 사용 경로도 구현했지만 실제 `lane_ipm.verified=false`로 보관한다. 합성 보정 통합 검사 통과를 실 보정 완료로 말하지 않는다.
차량·라바콘 크기/여유/GPS 장착/중앙선/관측 외측 경계로 offset 하한·상한을 정하고 기존 곡률·차체·충돌 검사를 재사용한다. 다른 반대 차로 물체는 후보 충돌 제약으로 처리한다.
정적 장애물 그룹과 마지막 충돌 이후 복귀를 명시하고, 관측 영역 밖의 알려진 마지막 라바콘 때문에 조기 복귀하는 것을 막았다. 주행 중 그룹이 늘면 제동 후 실제 정지 자세에서 재계획한다.
기존 PP/PID 두 파일은 백업과 해시 동일. 고정 모드3조건의 상태/offset/경로점도 백업과 동일. 관련197개 검사 및 후속54개 통과 기록은 tests.log/final_lane_tests.log에 있다(중복 합산 금지).
라바콘1개와3개 모두 정확한 합성 차선 + bicycle + 기존PP/PID + 반복재계획 모형에서 중앙선 월선→회피→복귀 통과, offset약2.201m/최대추종오차약0.109m. **실제 센서 회피 성공은 아니다.**
032423 raw134프레임 최종 부분 차선 영역44개/회피후보0개. 종방향 관측공백62, 신선도초과23, 반대외측차선부족5. 유효44개도 차량 footprint가 영역 밖이다. 자세한 결과는 recorded_032423.json 및 README.md를 본다. 모형 결과와 raw 결과를 섞지 않는다. 앞쪽 부분 영역만 보이면 런타임은 기존 장애물 제한 GPS APPROACH로 접근하며, 이전 Global Path 기준 센서 결과는 거부한다. 실제 센서 기반 회피는 여전히 미완료이며 새 프로필을 성공한 주행 설정으로 안내하지 않는다. live DDS 제한은 해제되지 않았다.

## 21:00 정지 후속 분석 (최신)

`validation/cone_stop_210016/README.md` 먼저 확인. 새 정지 로그에서 GPS→cone5.4773m, 지면/근접경계 실패, local_path0점 확인. 시각화에 선택경로 차체+여유 사각형/후보수/범례 추가, 센서 오류 STOP에 장애물 거리와 GPS 접근 불가 이유 추가. 관련 고유74개 검사 통과. 가상12조건 중2개 경로 생성, 첫 경로 bicycle+기존GoalControl 추종 ARRIVED/최대오차0.1612m/영역이탈·충돌없음. **실제 회피 해결 아님.** 032423 raw의 LiDAR 단차 기반 카메라 후보 필터 실험20프레임0유효0후보로 개선없어 되돌림, fallback=false 유지. live DDS 제한 지속. 새21시 기록에는 raw센서가 없어 해당 경사 오류 원인 확정 불가. 기존032423 raw는 확보·재사용했으므로 다시 요청하지 않는다.

## 먼저 읽을 내용
사용자가 요청한 현재 보관 지점이다. 실제 회피 성공은 아직 검증되지 않았다. 아래 미완료 내용을 숨기고 주행 가능/성공이라고 말하지 않는다.

## 실행 코드 위치
- 지도: /home/a/MORAI_Map_15_Points/run_map.sh 및 tools/, routes/, recordings/saved_places.json
- 실행기: /home/a/morai_ws/tools/resume_morai.sh
- lattice: morai_left_lattice.py, left_lattice.py, sensor_road_ros.py, sensor_road_geometry.py
- 제어: morai_goal_drive.py, goal_control.py, drive_safety.py, morai_drive_diagnose.py
- RViz: morai_map_goal.rviz(기존 전체 지도), morai_lattice_local.rviz(차량 주변 디버그), lattice_debug_view.py
- 런타임 지도: /home/a/morai_ws/maps/chungbuk_uni

## 실행 명령(각각 별도 터미널, 중복 실행 금지)
```bash
bash /home/a/MORAI_Map_15_Points/run_map.sh
bash ~/morai_ws/tools/resume_morai.sh rviz-lattice
bash ~/morai_ws/tools/resume_morai.sh sensor-lattice
bash ~/morai_ws/tools/resume_morai.sh drive
```
기존 전체 지도 RViz는 `bash ~/morai_ws/tools/resume_morai.sh rviz`.
기존 GPS/고정 offset demo lattice는 `bash ~/morai_ws/tools/resume_morai.sh lattice`.
지도·RViz는 제어를 실행하지 않는다. i 초기화 후 GPS 반영, 저장 목적지 선택, ExternalCtrl/D/Pause 해제 후 drive를 사용한다.
새 소스가 반영되면 lattice와 drive를 둘 다 재시작한다. 현재 정지 상태에서 무리하게 회피 전진을 강제하지 않는다.

## 사용자 최종 요구
장애물 없으면 기존 GPS 경로로 주행. 카메라/LiDAR의 오류나 준비 상태가 기본 GPS 주행을 막으면 안 됨.
라바콘/경로 장애물이 확인되면 카메라·LiDAR로 도로 상황/폭을 계산해 동적 offset 회피를 lattice에 전달.
초기 공통 진입 약20m에는 장애물을 설치하지 않음. 회피 후보와 실제 선택 경로를 시각화.

## 완료해 저장한 수정
- 지도15곳: 북쪽 연석 충돌 회차2개 자동 경로에서 제외, 활성127링크. 초기15+장소간210=225개 로컬 모형 검사 통과(실 MORAI 충돌 검증 아님).
- GPS 기본 FOLLOW와 optional background_perception을 분리. 확인된 장애물/회피가 없으면 센서 오류로 정지하지 않음.
- 먼 GT Rubber_Cone 때문에 즉시 멈추던 문제 수정: GPS APPROACH로 정지 여유를 남기며 접근. 실제 회피는 측정 폭 필요.
- 입력 영상32/점군12 버퍼에서 취득 시각 가까운 쌍 선택. 신선도 .5s/시각차 .12s 유지. 입력 freeze, pose 버퍼 잠금.
- MORAI raw TF의 map->base_link와 잘못 이름 붙은 base_link->map(LiDAR 장착)을 분리. 기록된 장착값 검사. 광학 좌표 합성. 무관한 TF 무시. 최근접 자세60ms 한도 유지.
- 15초 측정 노면/연속 연석 history. 과거 장애물 점유도를 현재 장애물로 재사용하지 않음.
- 중앙선을 도로 외곽으로 제한하지 않고 trial은 LiDAR 전체 연석 폭 사용.
- RViz /lattice/debug, map->lattice_view: 초록 실제 선택, 노랑GPS, 하늘색유효 후보, 빨강탈락/장애물, 파랑측정경계. 후보 미생성 시 사실대로 표시.
- 기록기137 문제: timeout/SIGKILL 대신 직접15초 구독/정상 파일 닫기. 명령 `bash ~/morai_ws/tools/record_sensor_calibration.sh`.

## 기록과 실제 실패 원인
1. diagnosis_20261109_021729_583534: GPS(13.15,3.29)에서 빈 장애물인데 센서 오류로 정지. 재생4개 오류 모두 새 코드 FOLLOW/5kmh 확인. validation/gps_sensor_failure_replay.json.
2. diagnosis_20261109_022934_003421: GPS(157.923,308.293), Rubber_Cone id3=(210.727,314.203), 직선53.13m/경로69m 앞을 보고 즉시정지. 방지턱 오인이 아니었음. 수정 재생 APPROACH 확인. validation/early_cone_stop_replay.json.
3. diagnosis_20261109_024342_884892: GPS(206.125,317.302)에서 cone앞 정지, local_path 0점. Unobserved lateral gap 및 pose 오류로 후보 미생성. validation/actual_avoidance_stop.png.

## 원본 ROSbag(모두 원래 경로에 보존)
- /home/a/morai_ws/recordings/sensor_calibration_20261109_013742_159654 : 초기 정지, 최초 보정 근거.
- /home/a/morai_ws/recordings/sensor_calibration_20261109_031825_744505 : 초기위치(-5.16,3.60), 라바콘없음. 잘못된 현장이라고 사용자에게 설명함.
- /home/a/morai_ws/recordings/sensor_calibration_20261109_032423_105301 : 가장 중요한 최신 현장 데이터. 영상447, LiDAR134, TF719, 객체1436개 메시지. 첫 GPS(191.899,327.900), id3 Rubber_Cone까지 약23m. 실제 원본 영상/점군이 확보됐으므로 다시 같은 기록을 요구하지 말고 이것으로 작업할 것.

## 마지막 작업: 미완료/WIP (중요)
생산 재생 `replay_sensor_perception.py`:
- 최신 현장 첫20프레임은 기존 코드 0개 유효, near-field left/right boundaries unavailable.
- camera_road_model.py를 새로 추가: 카메라 아스팔트 외곽 + LiDAR 높이 차로 확인하는 직선 도로 모델, 제한된 전후방 추정 및 불확실성 증가. 이 코드는 개발 중이다.
- 첫 프레임 수동 검사에서는 보수적 폭 약5.35~6.38m, 전방27.5m 모델, 차체 포함 검사 성공.
- 그러나 전체134프레임 재생은 5개 유효, 회피 후보 생성0개. 많은 프레임에서 카메라 외곽 RANSAC 인라이어 0.57~0.73으로 실패. 원본 재생 결과 validation/cone_032423_model_replay.json. 이 결과를 회피 성공이라고 말하지 말 것.
- WIP를 활성화한 채 남기지 않도록 sensor_road_trial_config.json의 camera_road_model_fallback=false로 돌려 보관함. 소스/실패 결과는 모두 남김. 나머지 이전 보완은 유지.
- 다음 점검: camera_road_model.visual_edges에서 지평선 가까운 잔디/건물 외곽이 y17m 등의 이상점으로 들어옴. LiDAR 확인 ROI와 정합해 잘못된 제안 제외 필요. 단순히 도로 폭/충돌 한계를 풀어 성공을 만들면 안 됨.
- 먼 cone은16채널 LiDAR 한 줄만 맞음: 첫 프레임 점3개는 local x≈24.13,y≈.25,z≈-.013, 전역 평면 기준높이 .032~.035m. 기존 measure_cones는 높이>.08 및 수직분포>.12를 요구해 놓침.
- 다음 작업안(아직 미구현): 실제 주황 후보 bbox=(314,250,5,5), LiDAR3점 거리 지지+영상 세로 형태+주변 노면 대비 높이로 희소 cone 검증. 모든 낮은 물체/방지턱을 무조건 제외하면 안 됨. GT id3와 세계좌표 오차 확인 필요.
- 전체 회피를 관측 범위 안에 반환까지 완성해야 해서 후보가 사라질 수 있음. 실제 road 모델 유효화 후 full footprint/조향/회피 진입 및 복귀 거리 실패를 정량 분석할 것. 현재 cone바로앞에서는 진입 공간이 부족하므로 초기위치부터 접근 시험이 필요할 수 있음.

## 재현 명령(ROS 네트워크 없이 실행 가능)
```bash
source /opt/ros/humble/setup.bash
source /home/a/morai_ws/install/setup.bash
cd /home/a/morai_ws/tools
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 replay_sensor_perception.py /home/a/morai_ws/recordings/sensor_calibration_20261109_032423_105301 --output /tmp/cone_replay.json
```
`--max-clouds 20`으로 짧게 검사 가능. 이 도구는 취득된 앞뒤 자세를 사용하는 오프라인 기하 검사이고 경로를 실제 실행하지 않는다.
코드 실행 환경은 ROS DDS UDP socket Operation not permitted로 live 주행 불가. 호스트 터미널 기록을 공유 파일에서 읽을 수 있음. 불필요하게 권한 재요청하지 말 것.

## 검증 범위
기존 관련 검사132개, 후속 동기화/통합85개 및최종17개 통과 기록. WIP camera_road_model.py는 이 통과 수에 포함되지 않음.
고정 offset/합성 도로에서는 lattice가 회피 후보 생성/충돌 검사 통과. 실제 현장 동적 폭 인식/회피 성공은 아직 미완료.

## 다시 이어갈 때
이 문서와 /home/a/AGENTS.md, /home/a/MORAI_COMMANDS.md를 먼저 읽고 마지막 최신 ROSbag부터 재현한다.
사용자에게 동일한 설명/좌표를 다시 요구하지 않는다. 저장된 코드를 실제 성공했다고 과장하지 않는다.
