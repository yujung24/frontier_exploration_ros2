# Codex 작업 진행 기록

## 2026-12-03 시작

- 루트 `/home/yujung/colcon_ws/src/frontier_exploration_ros2`, 브랜치 `method1`. `git status --short`에서 기존 사용자 변경 및 미추적 실험 자료 확인.
- 별도 `frontier_tasks.md`는 워크스페이스에서 발견되지 않았다. 루트의 `frontier_exploration_codex_tasks.md`를 기준으로 삼았다.
- `WORK_PROGRESS.md` 최신 절과 `test_videos/global_planning/verified_runs.csv`는 이전 환경에서 개별 성공 8건을 가리킨다. map_2/map_4의 과거 재검증 항목은 해소됐으며 실행별 설정 이력이 다르다.
- 범위는 환경·기준 지도 수정 및 최소 실행 검증, 선택기와 평가는 소스 분석이다.

| 단계 | 상태 |
|---|---|
| 1. 로봇·world·설정 확인 | 완료 |
| 2. 환경 적합성 판단 | 완료 |
| 3. 원본 보존 및 world 수정 | 완료 |
| 4. 기준 지도 동기화 | 완료 |
| 5. 시뮬레이션 검증 | 검증 필요 |
| 6. 선택기 구현 검토 | 완료 |
| 7. 비교 조건·평가 지표 검토 | 완료 |
| 8. 발표자료 가능성 검토 | 완료 |
| 9. 후속 개발 우선순위 | 완료 |
| 10. 보고서 | 완료 |

- 1·2단계 완료. Humble의 설치된 Gazebo Burger SDF와 실제 Nav2 rewrite를 확인했다. 8개 world의 좌표와 구조를 비교했다.
- 3·4단계 진행 중. 작업 트리의 원래 world와 PGM/YAML/원본 PNG를 `docs/frontier_environment_originals.tar.gz`에 보존했다. `map_4`의 벽과 `turning_corridors`의 벽 부착 chicane은 구조물이므로 유지한다.

- 3·4단계 완료. 원통 28개, Ø0.22–0.30m, 높이 0.35m. map_3 obstacle_03 중심 x를 4.79→5.10m로 이동. 6개 PGM 동기화, map_2·map_3의 벽과 겹친 기존 자유 셀 366·65개 정정.
- 5단계 진행 중. 자유/점유 투영 불일치 0셀과 스폰·끝점 연결성 확인. `/tmp/frontier-review/geometry.log`. 샌드박스에서 `gz sdf -k`는 getifaddrs 제한으로 종료.
- 6·7단계 진행 중. 소스 호출 흐름과 실제 설정 대조.
- SDF 8개 검사 통과. 첫 Gazebo 시도는 권한 승인 후 서버가 시작됐으나 ROS Python 노드의 NumPy import 실패로 스폰·커버리지 초기화에 실패했다. 시스템 Python 경로를 명시해 재시도한다. 첫 로그는 `/tmp/frontier-review/smoke/mixed_rooms/`.
- 6·7단계 완료. Safety는 내부 격자 경로, Observation은 광선당 첫 미지 프론티어 셀, Travel Time은 실제 Nav2 경로와 시간 모델을 사용한다. 런처의 Safety 전용 설정, Observation fallback 및 Travel Time의 별도 dispatch가 비교에 영향을 준다.
- 8·9단계 완료. 기존 시각 자료의 사용 범위 및 공통 스냅샷·시계·계측의 개발 우선순위를 정리했다. 10단계 보고서 작성 진행 중. 5단계 재시도와 병행한다.
- 5단계 중간 확인. 시스템 Python 경로로 mixed_rooms 재시도 후 Burger 스폰, SLAM, 양쪽 costmap, SmacPlanner2D 및 RPP 활성화 확인. `/tmp/frontier-review/probe.json`에 원통 2개의 스캔 표면 일치(4cm 허용), 원통 주변 SLAM 점유와 로컬/글로벌 inflation 표본을 저장했다.
- `PYTHONPATH="$PWD/scripts:$PYTHONPATH" /usr/bin/python3 /tmp/frontier-review/check_threshold.py` 합성 OccupancyGrid 검증 8/8 통과. 각 새 분모에 대해 90% 직전에는 이벤트 없음, 올림 임계 셀에서는 `target_reached` 이벤트 1회. 실제 주행 종료 결과는 별도 확인 중.

## 2026-12-03 최종 기록

- 5단계 최종 상태는 검증 필요. 8개 SDF 스키마, 변경 전후 벽·바닥 충돌 일치, 새 원통의 Visual/Collision 일치, PGM 투영과 90% 임계 이벤트는 확인했다. mixed_rooms에서 스폰, 센서, SLAM, 양 costmap과 Nav2 활성화, 일부 액션 성공을 실제로 확인했다.
- mixed_rooms 실제 미션은 360초 제한에서 **48.61% (9,419/19,377)**로 종료했다. `/tmp/frontier-review/smoke/mixed_rooms_1796268214/finished` 및 `coverage.log` 참조. `coverage.json`과 `mission.json`은 없고 검증기 종료 코드 1. FFprobe에서 부분 탐색 MP4 64.667초 확인. 후속 글로벌 경로 단계 미실행. 나머지 7개 월드의 라이브 미션은 이번 최소 검증 범위에서 수행하지 않았다.
- 10단계 완료. `FRONTIER_REVIEW_REPORT.md`에 A–H 결과, 실제 비용식, 동일 후보 비교의 선행 조건, 공통 평가 작업 순서와 검증 한계를 작성했다. `git diff --check` 통과. 이번 변경은 6개 world, 6개 PGM, 원본 압축, 보고서와 이 기록에 한정했다.
- 재개 시 `FRONTIER_REVIEW_REPORT.md` G와 런타임 검증 기록을 먼저 읽는다. mixed_rooms에서 목표 실패 직전의 /map, costmap, 후보 집합과 NavigateToPose 결과를 기록한다. 실행은 `scripts/validation/README.md` 빌드 후 환경과 결과 경로를 분리해 `bash scripts/run_mode1_validation.bash mixed_rooms`로 재현할 수 있다. 시스템 ROS Python에서 NumPy를 사용하고 ROS_LOCALHOST_ONLY/DDS 로컬 소켓이 필요하다. 임시 로그는 `/tmp/frontier-review/`에 있으며 원본은 프로젝트 내부 압축에서 복구할 수 있다.

## 2026-12-03 Safety 탐색 정체 후속 작업

- 48.61% 실행은 처음부터 실패한 상태가 아니었다. 일부 목표가 성공한 뒤 Nav2 abort와 임시 복귀가 반복됐고, 마지막에는 도달 가능한 후보 없이 시작점 부근에서 대기하다 제한에 걸렸다. 한 실행으로 전체 지도 실패 빈도를 추정할 수 없다.
- Safety 기본 런처의 costmap 통과 임계 65를 99로 변경해 비용 65–98의 inflation을 통과 비용으로 남겼다. inscribed/lethal 차단 및 Nav2의 충돌 검사 유지. 가까운 문 앞 관측점 허용 거리 0.80→0.35m, 실패 억제 영역 1.00→0.50m/확장 0.50→0.25m, TTL 90→45초. 새 설정 재실행 착수.
- 수정값 적용을 실제 로그에서 확인했다. mixed_rooms는 이전 48.61% 지점을 넘어 64.20%에 도달했다. 동일 수정으로 different_room_sizes·two_passages도 별도 ROS 도메인에서 실행 중이다. 결과 경로 `/tmp/frontier-review/recovery/<world>/`.
- mixed_rooms에서 90.72% (17,579/19,377) 탐색 종료 이벤트와 글로벌 Smac 경로 152 poses·9.52m를 확인했다. 최종 주행 검증 중이다. 동시간대 다른 두 대표 월드도 탐색 지속 중이다.
- 동일 Safety 설정으로 mixed_rooms **90.72% / 9.520m**와 different_room_sizes **94.64% / 11.098m**의 최종 목적지 주행 및 결과 검증이 통과했다. two_passages는 90% 미만에서 시작점 복귀 계획이 no valid path로 실패해 진단 중이다.
- two_passages 최종 74.48% (13,791/18,517), 360초 제한 종료. Nav2 Smac의 반복적인 시작점 계획 실패를 관찰했다. 대표 3개 중 2개 미션 완료. 보고서의 Safety 정체 후속 수정 절과 검증 README에 기록했다. 이전 실험 CSV는 당시 설정의 근거로 보존했다.

## 2026-12-03 다중 맵 재검증 및 계측

- 후속 요청에 따라 코드 수정 범위에 평가 계측을 포함한다. 동일 Safety 기본 설정으로 현재 8개 월드를 각 1회 실행하는 검증 배치를 시작한다. 이전 영상/CSV와 새 배치의 결과를 따로 보존한다.
- coverage monitor에 지도 샘플별 ROS 시각, 첫 지도 대비 경과 시간, 분자·분모·탐색률 CSV를 추가하고 90% 고정 하한을 제거했다. 실행기가 작업 트리의 모니터를 사용하며 기본 Safety 외 Observation/Travel Time 모드도 선택할 수 있게 했다.
- 다중 맵 배치를 별도 ROS 도메인 101–104로 시작했다. 맵별 제한 420초, 동일 Safety 설정. 저장 경로 `test_videos/safety_matrix_20261203/`. 종료 사유와 성공/실패를 분리하는 `scripts/validation/summarize_runs.py`를 추가했다.
- 수정 모니터에서 90% 직전/도달 경계값 8/8 재검증 통과. 라이브 첫 4개 맵의 CSV 기록을 확인했고 mixed_rooms는 90.78% 도달. 실행 wrapper 사본과 입력 체크섬을 배치 폴더에 보존했다.
- 80%, 90%, 95% 직전/도달 경계값 검증 각 8/8 통과.
- turning_corridors 런타임 조사에서 SLAM 시작점 주변 5×5가 모두 자유값 0이지만 동일 위치의 글로벌 costmap 중심은 99, 주변은 100인 것을 확인했다. 이미 관측한 시작점 복귀도 Smac이 거부한 원인 후보로 좁혔다. 기본 설정과 분리해 글로벌 scan obstacle layer만 끌 수 있는 옵션을 추가했다. 로컬 센서 장애물과 inflation은 유지한다. 변형 설정 재시도 결과는 별도 집계한다.
- 두 기본 실행 완료: mixed_rooms 90.78%, different_room_sizes 92.40%. two_passages 기본 실행은 90.39% 종료 이벤트를 기록했지만 고정 시작점 복귀가 abort되어 미션 실패. turning_corridors 기본 실행은 420초 제한, 최종 45.38% 및 최고 68.42%. 이는 SLAM 자유 셀 평가의 시점별 변동도 포함한다.
- C++ dispatch에서 도달 가능한 프론티어가 없을 때 성공한 임시 복귀를 반복 전송하던 latch 초기화 위치를 수정했다. 기존 회귀 테스트에 복귀 성공 이후 같은 요청이 재전송되지 않는 조건을 추가했다. 진행 중 실험의 설치 바이너리는 변경하지 않았으며, C++ 수정은 별도 빌드로 검증한다.
- 변경된 core를 빌드하고 새 라이브러리를 사용해 `test_frontier_suppression` 13/13 통과. 두 변형 런처의 생성 YAML에서 글로벌 obstacle false, 로컬 voxel true를 확인했다. 변형을 기본값으로 승격하지 않았다.
- 실행 종료 확인. 기본 8건 + 글로벌 장애물 레이어 변형 2건, 총 10건. 기본 4/8 탐색 목표 도달, 3/8 미션 및 영상 통과. 변형 두 건은 미도달. 두 배치의 results.csv와 기본 배치의 coverage_curves.png를 생성했다. 10건 라이브 결과는 동일 기존 설치 바이너리 기준이며 후속 C++ 수정은 CTest 7/7 및 관련 회귀 13/13으로 검증했다.
- `FRONTIER_REVIEW_REPORT.md`의 10건 배치 절에 최종 집계와 남은 문제를 기록했다. 최신 결과에서 다수 미션의 90% 도달은 입증하지 못했다. 세 모드의 실험 비교·동일 후보 및 특화 계측도 남아 있다.

## 실패 맵 원인 조사와 새 빌드 재시험

- map_1·map_2는 마지막에도 새 프론티어를 전송하고 있었으며 420 wall초 동안 지도 시뮬레이션 시각은 각각 297초·240초뿐이었다. 동일한 지도에서 더 긴 wall 한도와 낮은 병렬도로 재확인한다.
- map_3·turning_corridors는 자유 셀 급감과 Smac 경로 실패를 함께 관측했다. two_passages는 90% 도달 후 고정 시작점 접근 경로가 끊겼다. 루프 폐쇄가 원인인지 기존 로그만으로는 확정할 수 없어, SLAM 루프 폐쇄만 끌 수 있는 시험 옵션을 도입했다. 기본 동작은 유지한다.
- 임시 복귀 재전송 수정본으로 전체 Release 빌드 후 실패 5맵을 별도 결과 디렉터리에서 재실행한다.
- Release 빌드 성공. 새 설치본과 세 ROS 도메인으로 재실행을 시작했다. 동시에 최대 3건, wall-time 안전 한도 1,050초. map_1·2는 기존 SLAM, turning_corridors·map_3·two_passages는 루프 폐쇄 비활성. recorder의 OpenCV 스레드 수를 1로 제한해 동시 실행 부하를 줄였다. 결과 및 실행 명령은 `test_videos/safety_failure_retry_20261203/`.
- 기존 배치의 최대 지도 갱신 하락: map_3 198.5→199.2 sim초에 65.03→46.76%, turning_corridors 95.0→95.9 sim초에 68.42→45.31%. map_1·2의 각 최댓값 하락은 0.15%p 미만이었다.
- 새 빌드 및 루프 폐쇄 비활성 turning_corridors는 **92.05%, 9.548m, 미션 및 영상 검증 PASS**. SLAM 생성 YAML에서 `do_loop_closing: false` 확인. 한 건에서 개선됐으며 개별 원인 분리까지는 확인하지 않았다. map_2는 이전 최종값을 넘어 계속 탐색 중.
- map_2 재실행 **90.04%, 15.558m, 미션 및 영상 검증 PASS**. 탐색 목표 도달에 첫 지도부터 324.0 sim초가 필요했다. 이전 420 wall초 실행은 약 239 sim초에 종료됐다.
- map_1도 91.09% 도달, 14.12m 글로벌 경로 생성 확인. 완료 여부를 확인 중이다. 전체 새 설치본 CTest 7/7 통과.
- map_1 **91.09%, 14.119m**, two_passages **91.29%, 10.503m** 미션 및 영상 검증 통과. map_1은 첫 지도 이후 도달에 439.5 sim초를 사용했다. two_passages는 기존 실패 시점과 유사한 229.4 sim초에 목표를 달성하고, 이전에 abort됐던 고정 시작점 복귀를 마쳤다. 남은 map_3은 82.26%에서 계속 진행 중.
- map_3 1차 재실행 **91.88%**로 탐색 목표는 달성했다. 고정 좌하단 시작점 (-0.72,-4.32) 접근 도중 Smac no valid path가 반복돼 복귀 실패. 정해진 두 끝점을 동일 모서리 내부로 각각 X/Y 0.30m 옮겨 벽에 인접한 좌표의 여유를 늘리고 map_3을 다시 실행한다. 변경한 좌표는 기존 경로 길이와 같은 구간의 성능 비교에 쓰지 않는다.
- map_3 좌표 결정 갱신. 이전 시작점에서 0.30m씩 이동하면 남서쪽 원통 때문에 격자 여유가 약 0.46m였다. 기존 시작점에 가장 가까운 0.65m 기준 자유 셀인 (-0.425,-2.925)를 같은 남서쪽 방 안에서 선택했다. 도착점 (9.63,4.03)의 격자 여유도 0.65m다. 이전 두 끝점은 각각 0.35m였다.
- map_3 새 끝점 실행 `map_3_1796271953` **90.32%, 244 poses / 13.539m, 미션 및 영상 검증 PASS**. 로봇 탐색 종료에 가까운 시점의 SLAM·글로벌 costmap 끝점 셀 자유값 확인. 원래 끝점의 실패도 같은 배치의 CSV에 남겼다.
- 이전 실패 5개 월드 전부에서 재현 가능한 명령과 성공 실행을 확보했다. 실험 조건 이력은 보고서에 명시했다. 최신 Release 빌드와 CTest 7/7 통과, `git diff --check` 통과.

## 2026-12-03 Safety 시간·장애물 여유 비교

- 사용자 요청에 따라 동일 mixed_rooms에서 Safety, Observation, Travel Time 각 1회를 시작했다. 결과와 공통 파라미터는 `test_videos/safety_tradeoff_20261203/`. 루프 폐쇄 비활성, 동일 Nav2 및 90% 기준. 내부 모드별 후보/실패 처리 차이는 여전히 적용된다.
- 기준 지도 점유 셀 EDT에 odom 좌표를 투영하고 0.10m 원형 footprint를 뺀 근사 여유를 기록한다. 90% 이벤트까지 여유 0.15m 미만의 이동 시간/거리 비율, 최소·평균·5백분위, 실제 이동거리, 시작 표식부터 90%까지 sim-time을 집계한다. 정지·후속 주행은 근접 주행 집계에서 제외한다.
- 초기 Travel Time 실행은 frontier 목록을 수신하지 못했다. C++은 서명이 동일하면 재발행하지 않는데 /frontier_list가 volatile이어서 Python 노드가 늦게 시작하면 초기 목록을 놓치는 경로를 확인했다. 발행/구독을 depth 1 transient_local로 맞추고 재빌드한다. 초기 실행은 실패 사례로 보존한다.
- mixed_rooms 첫 결과: Safety 91.10 sim초, 근접 이동거리 비율 0.25%; Observation 69.00 sim초, 근접 이동거리 비율 3.22%. 최소 모델 여유는 각각 0.124/0.080m, 평균은 0.524/0.621m라 서로 다른 지표 방향을 유지해 보고한다.
- 모드 3 transient_local 수정 Release 재빌드 성공, 같은 조건 재실행 중. 기본 Safety 결과의 최소·평균 방향이 달라 민감도 확인을 위해 가중치 2→8, 선호 중심 여유 0.50→0.85m 조건도 실행했다. Nav2 footprint, 거리 가중치, 월드는 동일하다.
- 모드 3 수정 재시험 90.94% 도달, 166.20 sim초. 근접 이동거리 비율은 기본 Safety 0.25%, Observation 3.22%, Travel Time 0.00%. 0.20m에서는 각각 4.95/12.70/6.96%로 재계산했다.
- Safety 선호 중심 여유 0.85m·가중치 8 재시험 90.59% / 110.30 sim초 / 근접 거리 2.76%. 평균 여유는 증가했으나 최소와 근접 비율 악화로 기본값 미적용. 결과, 설정, 실행 명령, 궤적은 `test_videos/safety_tradeoff_20261203/`에 보존했다.
- 최종 검증: 기본 Safety, Observation, 수정 Travel Time, 높은 여유 Safety의 네 실행 모두 미션 및 실제 계획 좌표/영상 디코딩 검증 통과. Travel Time 재시도 런처가 먼저 종료되어 이미 저장된 미션 JSON을 확인한 뒤 종료 표식을 써서 남은 녹화기가 MP4를 정상 종료하게 했다. 해당 ROS 도메인의 남은 실행은 정리했다. 최신 CTest 7/7, Python 구문, Bash 구문, git diff --check 통과.


## 모드 2·3 통합

- 통합 전 코드, 월드, 기준 지도, 작업 문서를 `method1` 커밋 `7b0b655`로 GitHub에 저장했다. 생성 영상과 원시 로그는 로컬 `test_videos/`에 보존했다.
- 모드 2는 알려진 벽까지 센서 거리·시야각을 따라 광선을 쏘고 미지 셀을 중복 없이 면적으로 환산한다. 팀원 브랜치의 주변 점유 비율·평균 cost 페널티를 반영하고 미지 cost의 부호를 보존했다.
- 모드 3은 연속 시간 모델의 직선·곡선·제자리 회전 비용을 활용하며, 탐색 목표 도착 자세를 경로 끝 진행 방향으로 정한다. 팀원 브랜치의 미지 통과 가정은 `timing_allow_unknown` 옵션으로 제공한다. 기본 실행에서는 Nav2와 동일하게 미지 셀을 제외한다.
- Release 빌드 및 CTest 7/7 통과. 동일 길이 1m의 합성 경로에서 정렬된 경로 3.833초, 초기 90° 회전 또는 불필요한 최종 90° 회전이 있는 경로 5.717초를 모델에서 확인했다.
- 통합 Gazebo 결과는 로컬 `test_videos/mode_integration_20261203/`에 보존했다. 모드 2 관측 효율 0.712m²/s, 58.9 sim초로 기본 3모드 중 최고. 모드 1은 0.422m²/s, 98.7 sim초. 모드 3은 0.290m²/s, 143.3 sim초로 탐색을 마쳤으나 고정 최종 목적지 글로벌 계획이 실패했다.
- 모드 2 첫 실행 중 발견한 복귀 단계 시간 계측 초기화 누락을 공통 목표 전송 경로에서 수정했다. 수정본 모드 2는 최종 미션 완료. 모드 3 루프 폐쇄 비활성 재실행도 최종 미션 완료(37.9 sim초). 해당 재실행은 별도 조건이며 모드 3의 실주행 우위를 입증하지 못했다.
