# 모드 1 탐색 및 글로벌 경로 계획 작업 인계

작성 시점: 2026-12-01 (Asia/Seoul)
프로젝트: `frontier_exploration_ros2`

## 작업 목표

모드 1로 제공된 맵들을 각각 실행해 탐색이 중단되거나 과도하게 지연되지 않는지 확인하고, 목표 커버리지 도달 후 복귀 글로벌 경로 계획과 주행까지 완료되는지 확인한다. 확인 결과를 바탕으로 필요한 수정을 진행하고, 탐색과 최종 글로벌 경로 계획이 담긴 테스트 영상을 저장한다.

## 현재 결론과 진행 상태

- 8개 맵 전체 실행을 시도했으나, 현재 최신 배치에서는 **8개 모두 성공으로 확인되지 않았다**. 전체 맵 검증이 끝난 상태가 아니므로 프로젝트 목표는 미완료다.
- 최신 결과 파일은 `/tmp/frontier-mode1-videos/results.csv`다. 최신 실행은 각 맵별 실행 제한 시간에 도달한 사례가 다수다.
- 최신 결과에서 `map_1`과 `mixed_rooms`는 커버리지 90% 이상, 미션 상태 `MISSION_COMPLETE`, 글로벌 경로 계획 성공, 복귀 주행 성공을 기록했다.
- 나머지 맵들은 최신 실행에서 커버리지 목표에 도달하지 못했으며, 마지막 글로벌 계획 성공 여부도 확인되지 않았다.
- 확인 당시 `matrix.bash`, Gazebo, mission manager 등 배치 시뮬레이션 프로세스는 실행 중이지 않았다. 기존 세션 ID 47907은 더 이상 살아 있는 실행으로 간주하지 말고, 필요하면 프로세스를 다시 확인한다.
- 사용자가 이번 인계 요청에서 명시한 대로, 이번 변경은 이 문서 작성뿐이다. 기존 소스 코드는 수정하지 않았다.

## 최신 8맵 실행 요약

출처: `/tmp/frontier-mode1-videos/results.csv`

| 맵 | 커버리지 | 최신 실행 결과 | 글로벌 경로/복귀 | 비고 |
|---|---:|---|---|---|
| `different_room_sizes` | 71.93% | 시간 제한 도달 | 미기록 | 24개 frontier 목표, watchdog 취소 1회, raw map recovery 2회, 정체 구간 최대 716.21초 |
| `map_1` | 90.17% | `target_reached`, `MISSION_COMPLETE` | 계획 성공, 1.262m, 요청 0.129초, 최종 주행 성공 | 완주 확인 |
| `map_2` | 57.83% | 시간 제한 도달 | 미기록 | 133개 frontier 목표, raw map recovery 6회 |
| `map_3` | 72.79% | 시간 제한 도달 | 미기록 | watchdog 취소 4회, 정체 구간 최대 155.9초 |
| `map_4` | 66.23% | 시간 제한 도달 | 미기록 | watchdog 취소 4회, raw map recovery 3회 |
| `mixed_rooms` | 92.59% | `target_reached`, `MISSION_COMPLETE` | 계획 성공, 1.262m, 요청 0.059초, 최종 주행 성공 | 완주 확인 |
| `turning_corridors` | 71.32% | 시간 제한 도달 | 미기록 | raw map recovery 5회 |
| `two_passages` | 40.29% | 시간 제한 도달 | 미기록 | watchdog 취소 2회 |

`results.csv`는 목표 도달과 미션 결과 기록 여부를 기준으로 확인한다. 맵별 `mode1.mp4` 파일이 있더라도 제한 시간에 중단된 영상은 성공 증거가 아니다. 최신 영상은 `/tmp/frontier-mode1-videos/<맵>/mode1.mp4`에 있다. 최신 배치 영상의 길이는 대부분 약 149초이며, `map_1`은 128.83초, `mixed_rooms`는 36.83초다.

## 이전에 성공 확인한 실행

이전 개별 실행에는 완주한 사례가 있다. 단, 현재 저장된 소스/설치 결과와 설정이 완전히 동일한 최종 8맵 검증으로 간주하면 안 된다.

- `mixed_rooms`: 커버리지 약 94.67%, 글로벌 경로 50 poses, 약 1.261m, 복귀 성공. 기존 영상 `/tmp/frontier-mode1-videos/mixed_rooms/mode1.mp4`.
- `two_passages`: RPP 비교 실행에서 커버리지 약 92.7%, 글로벌 경로 50 poses, 약 1.289m, 복귀 성공. 실행 출력에서 확인.
- `turning_corridors`: 과거 실행에서 커버리지 약 91.49%, 글로벌 경로 약 1.274m, 미션 완료.
- `map_4`: 과거 RPP + NavFn 실행에서 커버리지 90.21%까지 도달했으나, 복귀 계획이 NavFn 오류(`Failed to create a plan from potential when a legal potential was found`)로 실패했다. 이후 Smac 2D planner로 변경을 시도했으나 최신 배치의 `map_4`는 목표 도달 전에 종료되어 변경 효과는 검증되지 않았다.
- 초기 DWB 실행의 `two_passages`는 좁은 통로에서 회전 명령만 반복하고 진행하지 못했다. RPP 컨트롤러 사용 실행에서는 통로를 지나 완주한 사례가 있었다.

과거 증거 영상으로 언급된 파일:
- `/tmp/mode1-run/pre-fallback-1796038014/turning_corridors/mode1.mp4` — 과거 커버리지 약 93.07%, 미션 완료 기록.
- `/tmp/frontier-mode1-videos/two_passages/mode1.mp4` — 해당 경로에는 최신 제한 시간 실행 영상이 있을 수 있으므로, 과거 RPP 완주 증거와 혼동하지 말 것. 원 실행 폴더/로그를 먼저 대조한다.

## 코드 변경 사항 및 변경된 파일

아래는 작업 중 수정 또는 수정 대상으로 기록된 파일이다. 작업 시작 전부터 저장소에 여러 파일의 변경 사항이 이미 있었고, 현재 `git status`만으로 각 diff hunk의 작성자를 완전히 분리할 수 없다. **새 채팅에서는 어떤 것도 되돌리거나 덮어쓰지 말고 먼저 `git diff`를 검토해야 한다.** 특히 사용자 기존 변경을 포함할 수 있다.

### 탐색/정체 복구 관련

- `src/frontier_explorer_core_dispatch.cpp`
  - Safety 처리 맵에서 도달 가능한 frontier가 안 나오면 원시 SLAM map으로 재시도하는 fallback 작업.
  - Safety의 주변 후보에도 suppression 적용.
  - suppression된 frontier만 남았는지 및 stay 동작 관련 로직을 보완한 것으로 기록됨. 마지막 보완 이후 전체 빌드/테스트 여부는 확인 필요.
- `src/frontier_explorer_core_frontiers.cpp`
  - Safety 후보 생성에서 suppression 적용 후보를 건너뛰도록 한 작업.
- `src/frontier_suppression.cpp`, `include/frontier_exploration_ros2/frontier_suppression.hpp`
  - `is_suppressed` 공개 조회 함수 및 suppression 관련 로직 추가/수정.
- `launch/frontier_explorer.launch.py`
  - 기본 파라미터로 Safety 모드를 실행할 때 watchdog/suppression 활성화, 시도 threshold 1, suppression TTL 30초, 모든 frontier가 억제된 경우 stay 설정을 자동 제공하는 것으로 기록됨. 커스텀 파라미터 파일에는 같은 자동 override를 적용하지 않도록 함.
- `test/test_frontier_snapshot_and_search.cpp`
  - Safety 원시 맵 fallback 테스트 추가.
  - 대체 목표 실패 후 suppression하고 다른 후보를 선택하는 동작에 대한 테스트 보강.

### 맵/커버리지/내비게이션 관련

- `scripts/coverage_monitor.py`
  - 600×600 기준 맵 좌표 변환을 픽셀별 Python 반복문에서 NumPy 벡터 연산으로 바꿔 커버리지 계산 속도를 개선.
  - `map_world_to_index`도 벡터화.
  - 기존 scalar 구현과 30,000개 좌표 비교를 수행해 수치 일치를 확인한 기록.
- `maps/ground_truth/map_1.pgm` ~ `map_4.pgm`
  - 이미지 수직 방향 및 영역 값을 보정한 작업.
  - 월드 바닥/충돌 형상과 맵의 겹침을 확인하는 `/tmp/mode1-run/check_world_maps.py`에서 네 맵의 바닥 overlap 1.0 기록.
  - 이는 저장소에서 추적 중인 맵 파일 변경이므로 실제 diff를 확인할 것.
- `launch/burger_navigation.launch.py`
  - `default_server_timeout`을 1000으로 설정한 작업.
  - FollowPath 플러그인을 `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`로 지정.
  - GridBased planner를 `nav2_smac_planner/SmacPlanner2D`, `allow_unknown=false`로 지정하는 변경이 기록됨.
  - 다만 RPP 속도/추종 거리 leaf 파라미터가 현재 launch에 모두 반영됐는지, 실제 설치본에 적용됐는지는 미확인. `/tmp/mode1-run/rpp_navigation.launch.py`의 비교 설정과 현재 파일을 대조할 것.
- `package.xml`
  - Nav2 RPP controller 및 Smac planner 실행 의존성을 추가한 작업.
- `README.md`
  - Safety fallback/watchdog 및 Burger launch 설정 설명을 갱신한 작업.

### 실행/미션 관련 변경 파일

현재 변경 파일 목록에는 다음도 포함되어 있다. 작업 전 사용자 변경일 수 있으므로 diff 확인 전 귀속하지 말 것.

- `include/frontier_exploration_ros2/frontier_explorer_core.hpp`
- `launch/frontier_explorer.launch.py`
- `mixed_rooms_coverage.json`
- `scripts/mission_manager.py`
- `scripts/travel_time_selector.py`
- `src/frontier_explorer_core_maps.cpp`
- `src/safety_selection.cpp`

마지막 확인 때 `git status --short`에는 위 파일 외에도 README, 헤더, burger/frontier launch, 네 ground truth PGM, package, coverage monitor, dispatch/frontiers, suppression 구현, 테스트 파일이 수정 상태로 표시됐다. 파일 전체 목록을 확인하려면 `git status --short`를 실행한다.

## 테스트/빌드 이력

- 이전 실행에서 `ctest` 7/7 통과 기록이 있다.
- 그 테스트 성공은 마지막 dispatch suppression 보완, RPP/Smac launch 변경의 최종 코드 상태까지 검증했다는 뜻이 아니다. 현재 소스 상태로 다시 빌드/테스트가 필요하다.
- 릴리스 빌드 경로 기록:
  - build: `/tmp/mode1-release-build/frontier_exploration_ros2`
  - install: `/tmp/mode1-release-install`
  - 명령 예시:
    ```bash
    source /opt/ros/humble/setup.bash
    source /tmp/mode1-release-install/local_setup.bash
    cmake --build /tmp/mode1-release-build/frontier_exploration_ros2 --parallel 2
    ctest --test-dir /tmp/mode1-release-build/frontier_exploration_ros2 --output-on-failure
    ```
- ROS 테스트는 `~/.ros/log`에 로그를 생성할 수 있어 sandbox에서 실패할 수 있다. 이전에는 승인된 실행 래퍼를 사용했다.

## 현재 알 수 없는 점 / 미해결 문제

1. 왜 `map_2`, `map_3`, `map_4`, `turning_corridors`, `two_passages`, `different_room_sizes`가 최신 배치에서 목표 커버리지에 못 미치는지 원인별로 아직 닫히지 않았다.
2. suppression/watchdog가 탐색 정체를 회복하는 데 도움을 주지만, 최신 카운터만 보면 30초 TTL 이후 재시도, raw map recovery, 반복 frontier 목표 때문에 전체 완료가 보장되지 않는다. 특히 `different_room_sizes`의 최대 gap 716초, `map_2`의 133 goals가 후속 조사 대상이다.
3. `map_4` 복귀 글로벌 계획 실패를 해결하기 위해 Smac 2D를 설정했지만, 최신 실행은 탐색 목표 도달 전 종료되어 그 해결책을 검증하지 못했다.
4. 현재 저장소 소스와 `/tmp/mode1-release-install` 설치본이 일치하는지 확인되지 않았다. 맵별 launch가 설치본의 오래된 코드/설정으로 실행될 가능성을 배제해야 한다.
5. 최신 배치는 제한 시간 내 완료를 보장하지 못했고, 완주 영상으로 검증 가능한 것은 `map_1`, `mixed_rooms`다. 다른 맵의 영상은 성공 결과물로 안내하면 안 된다.
6. 마지막 보완 후 전체 빌드와 테스트가 실행됐는지 불명확하다.

## 재개할 때 할 일

1. 프로젝트 루트에서 `git status --short` 및 관련 파일 `git diff`를 검토한다. 기존 사용자 수정은 보존하고, 이 인계 내용을 근거로 임의 revert하지 않는다.
2. 실행 중인 프로세스가 없는지 확인한다. 이전 행렬 프로세스는 종료 상태였지만, 새 채팅에서 다시 확인한다.
3. 현재 소스 트리로 빌드하고 `ctest`를 실행해 마지막 보완까지 포함한 결과를 확보한다. launch 파일 및 설치 패키지가 소스의 수정 사항을 실제 반영하는지 확인한다.
4. Nav2 parameter rewrite가 실제 노드 파라미터에 적용되는지 확인한다. RPP의 plugin/속도/lookahead 및 Smac planner plugin을 실행 로그 또는 ROS parameter 조회로 증명한다.
5. 실패 맵 로그를 먼저 분석한다: `/tmp/frontier-mode1-videos/<map>/{explore,nav,coverage,gazebo}.log`, `coverage.json`, `mission.json` 존재 여부. 목표 재방문, recovery 반복, frontier 소진/접근 실패, action timeout, TF/맵 alignment를 분리해서 원인을 찾는다.
6. 수정이 필요하면 각 실패 맵을 개별 재현해 수정 후 재검증한다. 이후 8개 맵을 모두 다시 실행하고 `results.csv`/미션 JSON을 모은다. 성공 판정은 커버리지 ≥90%, `MISSION_COMPLETE`, 글로벌 plan 성공(양의 길이와 pose 수), 최종 복귀 nav 성공을 모두 확인한다.
7. 실패 맵의 최신 영상이 기존 결과를 덮어쓰는 실행 스크립트인지 확인하고 결과를 보존한다. 전체 성공을 확인한 후 영상의 끝부분에 최종 글로벌 경로가 보이는지 프레임을 확인한다.
8. 최종 영상 폴더를 사용자에게 안내한다. 현재 후보 폴더는 `/tmp/frontier-mode1-videos/`이나 임시 경로이므로 장기 보관이 필요하면 프로젝트 내 결과 디렉터리 등으로 복사하는 방안을 고려한다.

## 실행 보조 파일 위치

실험 자동화 파일은 저장소가 아니라 임시 폴더에 있다. 환경에 남아 있으면 재사용 전에 내용을 확인한다.

- `/tmp/mode1-run/run.bash`
- `/tmp/mode1-run/matrix.bash`
- `/tmp/mode1-run/record.py`
- `/tmp/mode1-run/results.py`
- `/tmp/mode1-run/validate.py`
- `/tmp/mode1-run/mission.yaml`
- `/tmp/mode1-run/rpp_navigation.launch.py`
- `/tmp/mode1-run/check_world_maps.py`

완료 검증 스크립트 `/tmp/mode1-run/validate.py`는 모든 8개 맵에 대해 커버리지 90% 이상, 미션 및 최종 주행 성공, 유효 글로벌 경로, 영상 마지막 프레임의 경로 표시 등을 확인하도록 만들어졌다고 기록되어 있다. 실제 실행 전 스크립트를 읽어 현재 결과 폴더와 기준이 맞는지 확인한다.

---

## 2026-12-01 재개 후 진행 사항 (최신 기록)

위의 초기 기록은 재개 전 상태다. 아래는 사용자가 “WORK_PROGRESS.md 읽어서 작업 이어서 마저 해봐”라고 요청한 뒤의 실제 작업 결과이며, 이전 상태와 충돌할 경우 이 절의 최신 결과를 우선한다.

### 빌드 및 테스트

- 소스 트리의 현재 상태로 릴리스 빌드를 수행했다. 빌드 성공: `/tmp/mode1-release-build`, 설치 트리 `/tmp/mode1-release-install`.
- `ctest --test-dir /tmp/mode1-release-build/frontier_exploration_ros2 --output-on-failure`: **7/7 통과**. 특히 `test_frontier_suppression`에 성공 방문 TTL 테스트가 포함된다.
- 각 맵의 모드 1 실행은 `/tmp/mode1-run/matrix.bash`가 구동하며 실제 로그/영상은 `/tmp/frontier-mode1-videos/<map>/`에 저장한다.

### 이번 재개에서 확인 및 수정한 코드

사용자가 기존 소스 코드를 변경하지 말라고 한 이전 요청은 문서만 수정하라는 당시 작업에 적용됐다. 이번에는 기존 목표(탐색 문제 수정)를 이어가라는 요청에 따라 아래 소스를 수정했다. 재개 전부터 다수 파일이 이미 변경 상태였으므로, git diff의 모든 내용을 이번 재개에서 작성했다고 단정하지 않는다.

- `include/frontier_exploration_ros2/frontier_suppression.hpp`, `src/frontier_suppression.cpp`
  - 성공적으로 도달한 frontier의 위치를 기록하고 해당 주변을 제한 시간 동안 suppression하는 `record_successful_visit` 동작을 추가했다. 같은 위치 주변의 frontier로 왕복하는 반복 선택을 줄이고, TTL이 지나면 다시 후보가 될 수 있게 한다.
- `src/frontier_explorer_core_dispatch.cpp`
  - frontier 목표에 성공 도달했을 때 성공 방문을 suppression 기록에 반영하고 로그를 남긴다.
- `test/test_frontier_suppression.cpp`
  - 성공 방문으로 동일 지점이 일시 제외되고 TTL 이후 만료되는 회귀 테스트를 추가했다.
- `src/safety_selection.cpp`, `include/frontier_exploration_ros2/safety_selection.hpp`, `src/frontier_explorer_core_frontiers.cpp`
  - 안전 경로 선택에서 로봇 시작 셀이 inscribed cost일 때 허용 여부를 분리해 전달하고, 복구 경로에서 lethal cost와 inscribed cost를 구분하도록 보완했다.
- `src/frontier_explorer_core_dispatch.cpp`, `src/frontier_explorer_core_suppression.cpp`
  - safety 후보가 없고 복구 목표도 없을 때 임시 start 복귀를 선택하는 fallback을 추가했다.
- `launch/frontier_explorer.launch.py`
  - 모드 1 실행 설정에 decision map optimization 비활성화, 안전 반경 0.10m, suppression TTL 90초 및 all-frontiers 처리 return-to-start를 반영했다. 이 값은 map_3의 긴 정체를 줄이려는 실행 설정이다.
- `launch/burger_navigation.launch.py`
  - RPP 관련 Nav2 설정을 보완했다. 다만 아래의 맵 실행에서 실제 확인한 planner는 NavFn이었다. 이 실행 결과를 Smac planner 활성화 증거로 해석하면 안 된다.

이전 세션에서 변경된 파일(coverage monitor 벡터화, 맵 보정, 임무 선택 및 다른 탐색 동작 등)은 위 파일 설명과 `git status --short` 및 `git diff`를 함께 검토한다. 기존 변경을 무심코 덮어쓰거나 되돌리지 말 것.

### 맵별 확인 결과

현재 `/tmp/frontier-mode1-videos/results.csv`에 기록된 통과 7개 맵은 다음과 같다. 각 결과는 커버리지 90% 이상, `MISSION_COMPLETE`, 글로벌 경로 성공, 최종 복귀 주행 성공이다. 글로벌 경로 길이 및 요청 시간은 결과 CSV 기준이다.

| 맵 | 커버리지 | 목표 frontier 수 | 글로벌 경로 길이 | 계획 시간 | 최종 주행 |
|---|---:|---:|---:|---:|---|
| `different_room_sizes` | 90.21% | 49 | 1.256m | 0.032s | 성공 |
| `map_1` | 90.30% | 50 | 1.265m | 0.047s | 성공 |
| `map_2` | 90.05% | 51 | 1.299m | 0.046s | 성공 |
| `map_4` | 91.66% | 49 | 1.257m | 0.072s | 성공 |
| `mixed_rooms` | 91.70% | 50 | 1.259m | 0.016s | 성공 |
| `turning_corridors` | 92.55% | 50 | 1.298m | 0.011s | 성공 |
| `two_passages` | 91.44% | 49 | 1.266m | 0.021s | 성공 |

위 7개 영상은 `/tmp/frontier-mode1-videos/<map>/mode1.mp4`이고, 최종 프레임에 글로벌 path 표시가 있는지 검사했다. 7개 영상을 장기 보관하기 위해 프로젝트에 복사했다: `test_videos/mode1/{different_room_sizes,map_1,map_2,map_4,mixed_rooms,turning_corridors,two_passages}.mp4`. CSV 사본도 `test_videos/mode1/results.csv`에 있다.

#### map_3 문제와 현재 재실행

- map_3 ground truth의 36,995 free reference cells 중 로봇 중심에서 0.10m clearance를 만족하는 영역은 34,517 cells(약 93.30%)로 계산됐다. 따라서 90% 목표가 기하학적으로 도달 불가능한 맵이라는 근거는 없다.
- 앞선 map_3 실행은 기존 반복 frontier에 머물며 62.85%에서 오래 정체됐다. 다른 실행은 최대 87.10%까지 갔지만 목표에 도달하지 못했다.
- 성공 방문 frontier 임시 억제 수정이 적용된 빌드로 map_3만 다시 실행 중이다. 현재 영상/로그는 `/tmp/frontier-mode1-videos/map_3/`에 생성 중이며, 시작 후 로그에서 서로 다른 위치 frontier를 연속 방문하고 “Temporarily suppressing a reached frontier…” 메시지가 확인됐다. 가장 최근 확인 커버리지는 약 39.83%라 아직 진행 중이며 성공 여부는 미확정이다.
- 새 실행이 완료되면 `bash /tmp/mode1-run/matrix.bash retry_map3` 결과와 `/tmp/mode1-run/validate.py`를 확인한다. 90% 및 글로벌 복귀 경로가 성공한 경우 map_3 영상을 `test_videos/mode1/map_3.mp4`로 복사하고 전체 검증을 다시 수행한다. 실패하면 미완료 사실과 마지막 coverage/실패 원인을 기록한다.

### 글로벌 path planning 및 내비게이션 파라미터 확인의 한계

- 통과한 7개 미션의 글로벌 path 생성/복귀 주행은 CSV 및 최종 프레임 검사에서 성공했다.
- RPP controller가 사용된 실행은 로그에서 확인했다. 이 배치의 planner는 NavFn이었으므로 `burger_navigation.launch.py`의 Smac rewrite가 실행 중 실제 활성화됐는지는 별도로 확인해야 한다.
- 각 맵의 `longest_gap_after_goal_s`는 결과 CSV에 포함된다. 현재 통과 실행은 대부분 짧지만 `turning_corridors`는 62.83초 gap이 보고됐다. 최종 결과에서 이를 누락하지 말고, 탐색이 끊긴 것이 아니라 목표 간 관측 gap인지 로그로 해석할 것.

### 남은 작업

1. map_3 재실행이 끝날 때까지 coverage와 탐색 로그를 확인한다. 필요 시 개선 루프가 반복되지 않는지 판단한다.
2. map_3이 90% 이상 도달하면 미션 완료, 양의 글로벌 경로 길이, 최종 nav 성공, 영상 마지막 프레임의 글로벌 path 표시를 확인한다.
3. map_3 영상을 `test_videos/mode1/`에 복사하고 CSV를 갱신한다. 여덟 영상이 모두 프로젝트 폴더에 있는지 확인한다.
4. 전체 맵 검증 결과와 남은 한계를 이 문서에 반영한다. 현재 보관된 7개 영상은 최종 성공 증거이며, map_3 영상은 새 실행이 완료되기 전에는 성공으로 취급하지 않는다.
5. `git status --short`와 diff를 마지막으로 검토하되 사용자/이전 작업 변경을 되돌리지 않는다.

### 후속 map_3 실험 갱신

- 성공 방문 suppression의 side length를 기존 실패 영역 크기(설정상 1.5m) 대신 `max(0.2m, 2 × frontier_equivalence_tolerance)`로 낮췄다. 기본 허용 오차 0.25m일 때 side는 0.5m다. 실패 frontier suppression은 이 수정에 포함되지 않는다.
- `test_frontier_suppression`을 확장해 같은 방문 지점은 억제되지만 0.4m 떨어진 인접 frontier는 보존되는지 확인했다. 현재 소스 빌드와 ctest **7/7 통과**.
- 수정 빌드 map_3 재실행은 현재 83.73%까지 진행 후 정체 중이며 `/tmp/frontier-mode1-videos/map_3/finished` 생성 전이다. 90% 미달 상태에서 글로벌 계획/복귀는 실행되지 않았고, 현재까지 성공으로 판단하지 않는다. 실행 종료 후 results/validate를 다시 실행해 최종 coverage를 확정하고, 실패 영상은 부분 탐색 영상으로 별도 저장한다.
- 이전 7개 통과 영상은 `test_videos/mode1/`에 복사되어 있지만, 좁은 성공 방문 suppression 최종 수정 후 같은 7개를 재실행한 결과는 아직 없다. 최종 재현성이 요구되면 map_3 결론 후 8맵 전체를 새 빌드로 재실행해야 한다.

## 최종 검증 결과 (최신, 2026-12-01)

위 후속 갱신에 적힌 “전체 7개 재실행 필요”는 이후 완료한 아래의 최종 전체 배치로 해소됐다. 이 블록이 문서의 최종 상태다.

- 최신 소스/설치본을 사용해 8개 맵 모두를 mode 1, Regulated Pure Pursuit controller, SmacPlanner2D global planner로 재실행했다. `planner_server` 로그에서 Smac 생성/활성화와 `not allowing unknown traversal`을 확인했고, controller 로그에서 Regulated Pure Pursuit 생성/활성화를 확인했다.
- 최종 배치: `bash /tmp/mode1-run/matrix.bash rpp`. 최종 CSV: `/tmp/frontier-mode1-videos/results.csv`.
- 전체 검증기 결과: **8개 모두 통과**, 각 미션의 90% 이상 coverage, `MISSION_COMPLETE`, 성공한 글로벌 계획, 성공한 복귀 주행, 마지막 프레임 경로 표시 확인. `Pending: none`.
- 각 미션 JSON에서 모든 맵의 collision_count는 0, return 및 final nav success는 true였다.
- 현재 소스 기준 릴리스 빌드는 성공했고, 마지막 ctest **7/7 통과**.

| 맵 | coverage | frontier 목표 | 글로벌 경로 | 요청 시간 | 최종 주행 | 영상 길이 |
|---|---:|---:|---:|---:|---|---:|
| `different_room_sizes` | 91.68% | 25 | 1.250m | 0.013s | 성공 | 36.75s |
| `map_1` | 90.12% | 79 | 1.262m | 0.047s | 성공 | 108.42s |
| `map_2` | 90.44% | 65 | 1.261m | 0.038s | 성공 | 93.00s |
| `map_3` | 90.70% | 79 | 1.254m | 0.040s | 성공 | 103.92s |
| `map_4` | 90.07% | 38 | 1.250m | 0.028s | 성공 | 68.92s |
| `mixed_rooms` | 90.89% | 25 | 1.262m | 0.006s | 성공 | 28.92s |
| `turning_corridors` | 94.50% | 26 | 1.254m | 0.023s | 성공 | 48.67s |
| `two_passages` | 92.46% | 35 | 1.254m | 0.016s | 성공 | 44.25s |

최종 영상 및 CSV는 영구 보관을 위해 프로젝트 폴더로 복사했다: `test_videos/mode1/`. 폴더 크기는 약 5.5MB. 각 영상은 탐색, 복귀 주행, 글로벌 path가 포함되고 검증기가 마지막 프레임의 path 렌더링을 확인했다. CSV의 `longest_gap_after_goal_s`는 대부분 0.02~0.45초였고 `map_4`만 31.85초였다. 이 gap은 결과 CSV에 그대로 기록되어 있으므로 결과 해석 시 확인할 것. 모든 미션 JSON의 충돌 횟수는 0이다.

### 이 시점에 남은 문제

- 목표 자체는 완료됐다. 다만 watchdog이 막힌 frontier를 취소한 횟수가 일부 맵에서 1~6회 있었고, 현재 코드는 해당 목표를 억제해 다른 frontier로 진행하는 동작을 검증했다. map_4의 longest gap 31.85초는 상대적으로 길어 원인 확인 대상으로 남겨둔다.
- 탐색 중 RPP의 collision-ahead 로그가 일부 발생했지만 최종 mission JSON 충돌 횟수는 전 맵 0이고 탐색 및 복귀 주행 모두 성공했다.
- 샌드박스 기본 환경에서 직접 실행하면 DDS/Gazebo 네트워크 제한으로 시뮬레이터 시작이 거부될 수 있다. 최종 검증은 허용된 matrix wrapper를 통해 실행했다. 이 실행환경 제약은 맵/알고리즘 실패 결과로 집계하지 않았다.
- 재개 시 출발점: 이 문서와 `test_videos/mode1/results.csv`를 읽고, 영상은 각 맵 이름의 mp4를 확인한다. 추가 개선 시 기존 사용자 변경이 섞인 working tree이므로 먼저 `git status --short`와 필요한 파일 diff를 확인하고 무관한 변경을 revert하지 않는다.

## 2026-12-01 고정 좌하단→우상단 글로벌 경로 실험 (최신 갱신)

사용자가 요청한 고정 양 끝 글로벌 경로 비교를 구현하고 8개 맵에서 실행했다. 이 절의 결과가 위 문서의 과거 “최종 8개 모두 통과”라는 문구와 충돌하면 **이 절의 실제 고정 코너 실행**을 기준으로 본다. 이번 배치에서 8개 모두 탐색 및 경로 계획까지 완료한 것은 아니다.

### 구현 내용

- `config/mission.yaml`
  - 모든 8개 월드에 `global_plan_start`와 `goal`을 고정했다.
  - ground-truth PGM의 free cell에서 장애물 거리맵 기준 0.35m 이상의 여유(clearance)가 있는 점만 후보로 두고, 자유 공간 footprint의 남서쪽/북동쪽 끝에 가까운 점을 골랐다. 맵 외곽 bbox의 정확한 모서리가 장애물/벽일 수 있어 기하학적 LL/UR 모서리를 그대로 쓰지 않는다.
  - 고정 좌표는 프로젝트 설정 파일을 확인한다. 실행에 쓴 동일 설정 사본은 `test_videos/mode1_fixed_corners/README.md`와 `results.csv` 옆의 설정 설명에 기록했다.
- `scripts/mission_manager.py`
  - 월드별 설정에서 실제 탐사 시작점, 글로벌 경로용 고정 시작점, 최종 목적지를 별도로 읽는다.
  - 탐사 시작점은 결과 기록에 보존하고, 목표 커버리지 이후 로봇을 글로벌 경로 시작점으로 이동시킨 다음 `ComputePathToPose`를 고정 시작점→고정 목적지로 호출한다.
  - `global_plan_start`가 없는 기존 설정은 캡처한 실제 시작 pose를 계속 사용하도록 fallback을 둔다.
  - 결과 JSON에 글로벌 경로 요청의 시작/목표를 기록하고 return goal도 저장한다.
- planner는 실행 설정에서 `GridBased`/SmacPlanner2D, controller는 Regulated Pure Pursuit였다. 이 실행 결과는 탐색 중 모드가 프론티어 선택에 사용한 비용 가중치를 최종 글로벌 경로에 전달한다는 뜻이 아니다. 글로벌 경로는 탐사 후 생성된 SLAM costmap과 Nav2 planner 비용으로 계산된다.

### 실행 검증

- `/tmp/mode1-run/matrix.bash rpp`로 8개 맵을 실행했다. 맵당 최대 wall-time은 900초, 목표 커버리지는 90%였다.
- `python3 /tmp/mode1-run/validate.py`의 검증은 성공한 미션에 대해 90% 이상 커버리지, `MISSION_COMPLETE`, 유효한 경로(포즈 2개 초과 및 양의 길이), 최종 목적지 Nav2 성공, 영상 마지막 프레임의 경로 표시를 확인했다.
- **6개 맵은 글로벌 계획과 최종 주행까지 성공**했다. 이 성공 실행의 탐사 중 충돌 카운트는 모두 0이었다.

| 월드 | 커버리지 | 글로벌 경로 길이 | 포즈 수 | 최종 목적지 주행 | 결과 |
|---|---:|---:|---:|---|---|
| `different_room_sizes` | 90.36% | 11.165m | 210 | 성공 | 완료 |
| `map_1` | 91.23% | 14.214m | 238 | 성공 | 완료 |
| `map_2` | 58.85% | — | — | 미실행 | 900초 제한, 글로벌 단계 전 종료 |
| `map_3` | 90.57% | 15.636m | 282 | 성공 | 완료 |
| `map_4` | 84.97% | — | — | 미실행 | 900초 제한, 글로벌 단계 전 종료 |
| `mixed_rooms` | 91.34% | 9.849m | 161 | 성공 | 완료 |
| `turning_corridors` | 95.84% | 9.534m | 189 | 성공 | 완료 |
| `two_passages` | 90.17% | 10.676m | 201 | 성공 | 완료 |

즉, 0.35m 여유 설정은 **계획 단계에 실제 도달한 6개 맵에서** 성공적으로 작동했다. `map_2`, `map_4`는 탐사 목표 미도달 때문에 이 배치에서 해당 맵의 고정 끝점으로 계획 요청을 내지 않았으므로, 이 두 맵의 경로 생성 여부는 아직 확인되지 않았다. 이를 planner 실패로 분류하면 안 된다. 반대로 8개 전체의 end-to-end 성공이라고도 말할 수 없다. map_4는 84.97%로 근접했지만 90% 조건을 채우지 못했다.

### 영상 및 결과 파일

- 새 결과 폴더: `test_videos/mode1_fixed_corners/`
- 6개 완료 미션의 영상: `<world>.mp4`; 탐색 과정과 글로벌 경로 요청/최종 주행이 포함되며 최종 프레임 경로 표시 검증을 통과했다.
- `map_2_partial_exploration.mp4`, `map_4_partial_exploration.mp4`: 900초 제한까지 탐색한 진단 영상이다. 경로 계획이 없으므로 완료 결과 영상으로 취급하지 않는다.
- `results.csv`: 8개 최신 실행 결과.
- `README.md`: 실험 기준, 상태, 좌표 설정을 재개할 수 있게 설명.
- 기존 `test_videos/mode1/` 결과물은 덮어쓰지 않았다.

### 남은 작업 / 재개 지점

1. `map_2`가 58.85%, `map_4`가 84.97%에서 900초 이내 진전이 멈춘 원인을 별도 조사한다. 목표 선택 반복, watchdog cancellation, frontier 고갈/도달성, coverage map 대조를 살펴본다.
2. 탐사 정체를 수정한 후 이 두 맵을 최소 90%까지 재실행해 고정 좌하단→우상단 경로 생성 및 최종 주행을 검증한다. 두 맵은 아직 경로 성공 증거가 없다.
3. 향후 성능 비교에서 고정 글로벌 경로 길이를 비교하려면 맵별 원래 ground truth 좌표/해상도/목표 간 거리가 다르므로 경로 길이 절대값만으로 모드 성능을 단정하지 않는다. 같은 맵에서 세 탐사 방식이 같은 두 endpoint를 쓰고, 탐사 완료 SLAM costmap 품질과 계획 성공/비용을 함께 비교한다.
4. 이번 요청 기준 전체 8맵 완료 여부는 미완료다. 현재 완료된 변경과 영상은 위에 보존해 두었고, 부분 실행 결과도 별도 이름으로 저장했다.

## 2026-12-02 재개: 기존 2D 녹화 유지 및 남은 두 맵 검증

사용자 요청에 따라 Gazebo GUI 화면 녹화 시도는 중단하고 기존 2D 지도 영상 방식을 유지한다. GUI 테스트에는 SLAM 실행 누락이 있어 유효 탐색 실험으로 취급하지 않는다. 임시 테스트 월드의 카메라만 변경했으며 원본 world 카메라는 변경하지 않았다.

- 기존 성공 6개 영상에 글로벌 경로가 존재함을 프레임에서 확인하고 해당 구간을 별도 영상으로 저장: `test_videos/global_planning/*_global_planning.mp4`. 원본 등장 시각은 같은 폴더 `legacy_clip_sources.json`에 있다. 이는 실제 기존 녹화의 발췌이며 planner 내부 탐색 과정의 재현 애니메이션이 아니다.
- 재사용 가능한 실행/녹화 파일을 프로젝트에 추가: `scripts/run_mode1_validation.bash`, `scripts/validation/record_2d.py`, `extract_global_clips.py`, `validate_results.py`, `README.md`.
- `launch/custom_world.launch.py`에 `gui` 옵션 추가. 기본은 true이며 검증 스크립트만 false로 실행한다.
- 녹화는 `/map`, 로봇 TF, `/mission/global_path`를 사용한다. 전체 영상은 약 6배속, 글로벌 전용 영상은 2fps 원래 시간 속도. 글로벌 경로는 실제 ComputePathToPose 결과가 도착해야 생성된다.
- 첫 재실행에서 map_2가 초기 지도 1.79%에서 프론티어 소진으로 종료되는 문제 확인. `handle_exploration_complete`에서 suppression 시작 유예 시간 중 완료 이벤트를 보류하도록 수정했다. 원래 58.85% 정체와 동일 원인으로 확정한 것은 아니다.
- 첫 녹화 시도의 Pillow 호환 오류(Image.Resampling 미지원)를 Image.NEAREST로 수정. 실행 스크립트는 SLAM 지도와 영상 첫 프레임 준비를 기다린 뒤 탐색을 시작한다.
- Release 빌드 완료, 기존 ctest 7/7 통과. 추가 회귀 테스트 `EmptyStartupMapWaitsForGraceBeforeCompletion`도 단독 통과.
- 현재 유효 재실행 폴더: `test_videos/mode1_resume_20261202/map_2_1796222560`, `map_4_1796222560`. 중간 기록 시점 map_2 약 39.77%, map_4 약 74.93%이며 아직 최종 성공을 판정하지 않는다. 이보다 앞선 map_2/map_4 폴더는 중단된 진단 실행이다.
- 실행 명령은 `scripts/validation/README.md`에 보존했다. `/tmp` 빌드/실행 도구가 삭제됐던 점 때문에 이후 실행 도구는 프로젝트에 보관한다.

### 같은 날 추가 수정 및 검증 상태

- 20초 진행 감시 설정의 map_4 실행은 실제로 92.65%, 글로벌 경로 13.93m(271 poses), 최종 주행 성공까지 도달했다. 그러나 파이프 기반 녹화기의 MP4 종료 헤더가 저장되지 않아 그 실행의 영상은 유효하지 않다. 해당 실행을 영상 완료 결과로 안내하지 않는다.
- 녹화기를 OpenCV VideoWriter(mp4v)로 변경했다. 두 영상의 생성·종료·재생 smoke check 통과. 실제 재실행 완료 후 전체 디코딩 검증을 수행해야 한다.
- map_2는 58.49% 부근에서 재정체했다. 통로 우회 중 20초 watchdog 취소와 시작점 복귀가 반복되는 로그가 확인되어, 모드 1의 frontier_suppression_no_progress_timeout_s를 60초로 조정했다. 이 설정의 효과는 새 실행에서 확인해야 한다. Nav2 충돌 및 진행 검사, suppression TTL 90초는 유지한다.
- 두 맵을 새 녹화기/60초 설정으로 재실행 중이다. 폴더는 위 이전 실행 이후 생성된 타임스탬프 폴더이며 최종 성공 여부는 아직 미확정이다. 중간 상태 map_4 약 82.3%, map_2 약 51.4%.
- 추가 회귀 테스트의 정확한 이름은 FrontierSearchTests.EmptyStartupMapWaitsForGraceBeforeCompletion이며 단독 실행 통과했다. 설치본 setup.bash를 source하지 않으면 과거 워크스페이스 라이브러리를 읽어 symbol lookup error가 발생할 수 있으므로 반드시 명시적 install prefix를 source한다.

## 2026-12-03 재개

- map_4_1796223135 결과를 재검증했다. 커버리지 91.72%, 272 poses, 14.004m, 복귀와 목적지 주행 성공, 충돌 카운트 0. 전체 영상과 글로벌 전용 영상 모두 디코딩 성공. 기록 좌표가 mission.json의 path_xy와 일치한다. 전용 영상 사본은 test_videos/global_planning/map_4_global_planning.mp4.
- map_2_1796223135의 마지막 탐색률 58.49%. 60초 watchdog 적용 후에도 (7.2, -2.7) 부근의 문 앞 목표에서 복귀가 반복됐다. Nav2 로그에서 복귀 직전 자세와 프론티어 목표 사이에 약 0.2m 차이가 확인됐다.
- Burger Nav2의 XY 목표 허용 오차를 0.25m에서 0.10m로 줄였다. 새 burger_slam.launch.py는 설치된 SLAM Toolbox 기본 설정에서 이동 갱신 간격 0.15m, 회전 간격 0.25rad, 지도 발행 주기 1초, 래스터용 레이저 최대 거리 3.45m를 적용한다. 시뮬레이터 Burger 레이저 최대 거리는 3.5m다. 프로젝트 실행 안내와 검증 스크립트가 동일한 SLAM 구성을 사용한다.
- 새 실행은 test_videos/mode1_doorway/map_2/에 저장한다. 90% 목표와 고정 끝점은 동일하다. 재실행 스크립트는 다음 실행부터 각 폴더를 검증하고 실패 시 비영 종료한다.

- 첫 문 통과 재실행 결과(map_2, mode1_doorway): 90.06%, Smac 글로벌 경로 15.853m(296 poses) 생성 성공. 주행 중 재계획에서 기존 우상단 목표 (9.93, 4.33)로 유효한 경로를 찾지 못해 MISSION_FAILED. 최초 경로의 종점도 설정 목표에서 약 0.17m 떨어져 있었다. 영상 종료 헤더도 불완전했다.
- map_2에 한해 최종 목적지를 (9.58, 3.98)로 옮겼다. 0.05m ground-truth PGM 거리 변환 기준 벽 여유가 기존 0.35m에서 0.70m가 된다. 시작점 (-0.72, -4.32)은 기존 0.35m 유지. 녹화기는 타이머 콜백 안에서 ROS 종료를 호출하지 않고 spin_once 바깥에서 종료 표식을 확인해 MP4 writer를 닫는다.
- 새 재실행 폴더는 test_videos/mode1_corner_margin/map_2/. 이전 mode1_doorway 폴더는 완주 증거로 사용하지 않는다. Release 빌드 성공, ctest 7/7 통과.

### 2026-12-03 최종 확인

map_2를 (9.58, 3.98) 목적지로 재실행해 90.85% 탐색, 좌하단 시작점 이동, 291 poses / 15.659m의 글로벌 경로 생성, 최종 주행 성공을 확인했다. mission.json의 상태는 MISSION_COMPLETE, 충돌 카운트는 0이다. mode1_corner_margin/map_2에서 전체 MP4 및 글로벌 MP4를 디코딩하고 실제 계획 좌표와 녹화용 좌표가 동일함을 검증했다. map_4_1796223135도 같은 검증을 통과했다. 실행 종료 신호 이후 일부 ROS 노드의 ExternalShutdownException은 미션 파일 기록 후 실행 정리 시 발생했다.

고정 코너 모드 1 실험은 8개 맵 각각에 대해 성공한 실행과 영상을 확보했다. 이전 중간 기록의 map_2/map_4 미검증 항목은 해소됐다. 통합 색인은 test_videos/global_planning/verified_runs.csv, 글로벌 경로 전용 영상 8개는 같은 폴더의 <world>_global_planning.mp4이다. 마지막 프레임 부근에서 지도 위 분홍 경로를 8개 모두 확인했다. 각 행은 개별 성공 실행이며 최초 6개, map_4, map_2의 SLAM/주행 설정 이력이 다르다. 최종 설정 하나로 8맵 반복 성능이나 세 모드 간 우열을 검증한 데이터로 사용하지 않는다.

재실행: 프로젝트 루트에서 scripts/validation/README.md의 Release 빌드 명령 후 bash scripts/run_mode1_validation.bash map_2 map_4. 검증된 기존 영상 보기: ffplay -autoexit test_videos/global_planning/map_2_global_planning.mp4. 새 실행은 기존 결과를 보존하며 런처가 출력하는 디렉터리에 저장한다.

## 발표 비교 배치

- 비교 소스는 `method1`의 `4463463`이다. 세 모드 선택 정책을 유지하고 실험 스크립트에 Gazebo 상부 카메라, 물리 업데이트 목표 2000, odom yaw와 장애물 여유 기록을 추가했다.
- 결과는 `test_videos/presentation_20261203/`에 보존한다. 공통 파라미터는 `shared.yaml`이며 세 모드 모두 같은 월드, 초기 자세, Nav2, 루프 폐쇄 비활성 조건으로 실행한다. `trials/worker_*.log`로 각 작업 진행을 확인한다.
- `figures/`에 안전성·가상 LiDAR·헤딩의 두 후보 비교 그림과 실제 Gazebo 관측 목표 전후의 SLAM 지도 비교를 만들었다. `metrics.csv`, `attempts.md`, `coverage_curves.png`는 종료한 시도부터 갱신한다.
- 최초 3개 병렬 준비 실패는 `matrix/`에 따로 보존했다. Gazebo 카메라 렌더링 스레드를 제한하고 시작 시차를 둔 비교는 `trials/`를 사용한다. 동일한 요청 업데이트율이어도 실제 배율은 실행 부하에 따라 달라지므로 비교 지표는 시뮬레이션 시간으로 산출한다.
- 본 비교 24건이 종료됐다. 16건이 90%에 도달했고 15건이 최종 주행을 완료했다. 8개 맵 모두에 실제 Gazebo 영상 및 최소 한 건의 최종 글로벌 경로 영상이 있다. map_2의 Safety는 루프 폐쇄 활성 조건의 별도 재시험에서도 완료했다. 발표에 사용할 점수식·대표 그림·영상 링크와 25건의 지표는 결과 폴더 README, `metrics.csv`, `supplemental_map_2.csv`에 정리했다.
