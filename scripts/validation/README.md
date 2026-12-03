# 모드 1 재실행과 영상 저장

프로젝트 루트에서 실행한다. GUI 녹화 없이 Gazebo 서버, SLAM, Nav2, 탐색, 영상 기록을 함께 실행한다.

    source /opt/ros/humble/setup.bash
    CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths . --build-base /tmp/mode1-release-build --install-base /tmp/mode1-release-install --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
    bash scripts/run_mode1_validation.bash map_2 map_4

8개 맵 전체 재실행:

    bash scripts/run_mode1_validation.bash different_room_sizes map_1 map_2 map_3 map_4 mixed_rooms turning_corridors two_passages

기본 결과 위치: test_videos/mode1_resume_20261202/<world>/.
동일 폴더가 있으면 타임스탬프를 붙여 이전 결과를 보존한다.
MODE1_OUTPUT, MODE1_DOMAIN, MODE1_DEADLINE(기본 1200초), MODE1_INSTALL_PREFIX 환경변수로 변경할 수 있다.

- exploration_and_global.mp4: 전체 실행의 2D SLAM 지도, 로봇 궤적, 최종 글로벌 경로. 약 6배속.
- global_planning_and_navigation.mp4: /mission/global_path가 도착한 시점부터 최종 주행까지. 2fps 원래 시간 속도.
- mission.json: 실제 ComputePathToPose 경로 좌표(navigation.global_plan.path_xy), 길이, 시작/목표, 주행 결과.
- global_path_xy.json: 영상에 표시한 동일 글로벌 경로 좌표.
- coverage.json, 각 노드 로그, finished: 성공/실패 원인 확인 자료.

글로벌 경로 영상은 계획 결과와 주행을 표시한다. 수십 ms 내에 완료되는 planner 내부 탐색 노드 확장 과정은 녹화하지 않는다.

결과 검증(실제 생성된 폴더 경로를 지정):

    python3 scripts/validation/validate_results.py test_videos/mode1_resume_20261202/map_2 test_videos/mode1_resume_20261202/map_4

이전 성공 6개 영상의 글로벌 경로 구간만 추출:

    python3 scripts/validation/extract_global_clips.py

추출 영상은 test_videos/global_planning/에 저장한다. 원본의 경로 등장 시각은 legacy_clip_sources.json에 기록된다.

회귀 테스트(설치 경로를 source해야 기존 워크스페이스 라이브러리와 섞이지 않는다):

    source /opt/ros/humble/setup.bash
    source /tmp/mode1-release-install/local_setup.bash
    ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/mode1-test-logs ctest --test-dir /tmp/mode1-release-build/frontier_exploration_ros2 --output-on-failure

현재 모드 1 기본 실행은 초기 15초 동안 프론티어 소진 완료 판정을 보류하며, 탐색 목표의 진행 감시 시간은 60초다. 실패 억제 TTL은 45초다. Safety는 비용 99 이상을 차단하고, 0.35m 이상 떨어진 관측점을 검사한다. Nav2의 충돌·진행 검사는 계속 적용된다.

글로벌 경로만 재생하려면 프로젝트 루트에서 다음 명령을 실행한다.

    ffplay -autoexit test_videos/global_planning/map_4_global_planning.mp4

map_2의 문 통과 재실험에서는 Burger Nav2 XY 허용 오차 0.10m와 burger_slam.launch.py를 사용한다.
SLAM 지도 갱신 간격은 1초이며 0.15m 이동 또는 0.25rad 회전 후 스캔을 처리할 수 있다.
map_2 고정 목적지는 (9.58, 3.98)로, 기준 지도의 가장 가까운 장애물 셀과 0.70m 떨어져 있다.

## 다중 맵 결과

`MODE1_OUTPUT`으로 배치 디렉터리를 지정하고 `MODE1_DEADLINE`으로 맵별 wall-time 한도를 고정한다. 다른 ROS 도메인에서 병렬 실행하는 경우 Gazebo 포트도 도메인마다 달라진다. 모드 기본값은 `safety`이며 `FRONTIER_VALIDATION_MODE=observation` 또는 `travel_time`도 지정할 수 있다. 모드별 후보 처리 및 실패 복구 설정은 비교 전에 별도로 통일해야 한다.

`coverage_series.csv`는 SLAM 지도 수신마다 ROS 시간, 첫 지도 수신 이후 경과 시간, 커버리지 분자·분모·비율을 기록한다. 이 경과 시간에는 탐색 시작 전 준비 구간도 포함된다. 실행 중 종료된 미션은 마지막 표본을 남긴다. 아래 명령으로 종료된 디렉터리를 모아 CSV를 만든다.

    python3 scripts/validation/summarize_runs.py <배치 디렉터리>

`results.csv`는 최종 탐색률과 관측 최고 탐색률, 90% 이벤트와 미션 성공 상태를 별도 열에 기록한다. 90%에 도달하지 못한 실행의 도달 시간은 빈 값이다.

정적 월드에서 글로벌 레이저 표기의 영향을 확인할 때는 `FRONTIER_GLOBAL_SCAN_OBSTACLES=false`를 지정해 별도 배치로 실행한다. 글로벌 obstacle layer만 비활성화되고 SLAM static layer, 글로벌 inflation 및 로컬 voxel layer는 계속 사용된다. 기본값은 활성이다.

SLAM의 루프 폐쇄가 지도 정합과 복귀 경로에 미치는 영향을 재현하려면 `FRONTIER_SLAM_LOOP_CLOSING=false`로 실행한다. 기본값은 활성이다. 루프 폐쇄 설정과 동시 실행 수가 다른 결과는 동일 실험 조건으로 합산하지 않는다. 예비 시험에서 wall-time보다 시뮬레이션 진행량이 짧아질 수 있으므로 `coverage_series.csv`의 마지막 ROS 시각도 함께 확인한다.

## 안전 여유와 탐색 시간 비교

`FRONTIER_RECORD_CLEARANCE=1`은 탐색 시작 ROS 시각 및 odom/GT 기준 여유를 저장한다. 기준 PGM과 odom의 원점·축이 일치하는 시뮬레이션에 사용한다. 기본 비교 근접 기준은 추정 footprint 외곽 여유 0.15m다. 거리 가중치, 로봇 반경, 월드를 고정하고 `FRONTIER_SAFETY_PREFERRED_CLEARANCE`와 `FRONTIER_SAFETY_CLEARANCE_WEIGHT`로 Safety 정책을 조정할 수 있다. `FRONTIER_VALIDATION_PARAMS`에는 공통 YAML의 절대 경로를 지정한다.

    python3 scripts/validation/summarize_clearance.py <출력.csv> <실행폴더> [<실행폴더> ...]

`--near-threshold`를 사용하면 기록된 같은 궤적에서 임계값 민감도를 계산할 수 있다.


## 관측 면적 및 회전 비교

`coverage.json`의 `net_observed_free_area_m2`는 첫 SLAM 지도와 종료 지도 사이에
기준 지도의 자유 공간으로 확인된 **순증 면적**이다. 실험 초기 정지 상태의 관측량을
빼며, 지도 정합으로 잃은 자유 셀도 순증에 반영한다. 요약 CSV는 면적을 첫 지도
이후 시뮬레이션 시간과 탐색 이동거리로 각각 나눈 값을 제공한다. 모드 2의 목표별
가상 LiDAR 추정값은 explorer debug 로그의 `predicted_unknown_area_m2`에 기록된다.

미션 JSON은 탐색·복귀·최종 주행의 odom 누적 회전각을 기록한다. ±π 경계를 보정한
각도 변화의 절댓값을 합산하고, 0.10 rad/s 이상인 구간을 회전 시간으로 기록한다.
이 중 전진 속도의 절댓값이 0.02 m/s 미만인 구간은 제자리 회전 시간으로 기록한다.
CSV에는 별도의 최종 주행 시뮬레이션 시간도 포함된다. 이 시간에는 목적지 도착
자세가 포함되고, planner의 요청 시간은 미션 JSON의 글로벌 계획 항목에 별도로 남는다.
