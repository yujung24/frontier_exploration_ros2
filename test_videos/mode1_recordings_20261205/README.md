# 모드 1 · Safety 촬영 및 분석

> CSV·그림은 저장소에서 열 수 있습니다. MP4 링크는 녹화가 저장된 로컬 작업 공간에서 열립니다.
이번 배치는 TurtleBot3 Burger의 Safety 모드만 실행한다. 이전 3모드 배치와 새 촬영을 구분한다. 같은 스폰 `(0,0)`과 기본 방향, 공통 Safety 가중치 및 Nav2 설정을 쓴다. 모드 선택식과 주행 알고리즘을 변경하지 않았다. `map_1`·`map_2`는 이전 완주 조건을 따라 SLAM 루프 폐쇄를 켰고, 나머지 맵은 껐다. 그 차이는 맵 간 비교에 함께 표시한다. [공통 YAML](shared.yaml) · [입력 해시](inputs.sha256) · [소스 커밋](source_commit.txt)

## 녹화와 계측

- `gazebo_exploration_and_global.mp4`는 Gazebo의 실제 고정식 상부 카메라로 본 전체 실행이다.
- `gazebo_final_navigation.mp4`는 글로벌 경로 발행 직후부터 최종 목표까지의 Gazebo 카메라 영상이다.
- `global_planning_and_navigation.mp4`는 SLAM 지도 위에 Nav2가 실제로 발행한 경로와 로봇 궤적을 표시한다. 경로가 결정된 시점부터 기록한다.
- Gazebo 업데이트 목표율은 2000이다. 초기 실행은 `gz physics -u 2000`을 사용했다. 후속 촬영용 월드 사본에는 동등한 `real_time_update_rate` 값을 넣었다. 실제 배율은 `physics.log`에서 확인하며, 시뮬레이션 시간과 동영상 재생 시간은 구분한다.
- 90% 도달 시간이 기준이다. 도달하지 못한 시도는 마지막 지도 표본과 종료 원인을 남긴다. 90% 도달 후 복귀·글로벌 계획·최종 주행은 별도 성공 지표다.
- 근접 주행은 기준 점유 셀까지 odom 중심 거리에서 **반경 0.10m**를 뺀 추정 외곽 여유가 **0.15m 미만**인 이동 구간이다. 근접 거리 비율은 해당 구간의 거리/0.02m/s 이상 유효 이동거리다. 근접 시간 비율도 같은 조건의 시간 비율이다. 실제 물리 접촉은 미측정이다.
- 선속도 평균은 유효 odom 구간의 거리/시간, 절대 각속도 평균은 ±π 보정된 각 변화 절댓값의 합/시간이다. 정지 포함 평균과 이동 중/회전 중 평균을 CSV에서 구분한다.

## 실행 이력

[초기 실행 명령](run_mode1_batch.bash)으로 병렬 준비를 시도했다. 카메라·SLAM 준비 시간 초과, 속도 명령 중단, 실제 경과시간 한도에 걸린 시도를 원본과 함께 남겼다. 메모리 압박이 확인돼 동시에 실행하던 두 번째 자체 워커를 종료했다. [누락 맵 순차 실행 명령](retry_missing_videos.bash)은 첫 워커를 정리한 다음 아직 완주 영상이 없는 맵을 순차 실행한다. 모든 재시도는 접미사가 붙은 별도 폴더에 저장한다.

<!-- TRIAL_RESULTS -->
## 대표 완주 영상과 지표

영상이 확인된 완주 맵 8/8개. 아래는 맵별 첫 번째로 검증된 완주 기록이다.

| 맵 | 90% 도달(sim초) | 탐색 거리(m) | 외곽 여유 0.15m 미만 이동거리 비율 | 글로벌 경로(m) | 최종 주행(sim초) | 영상과 궤적 |
|---|---:|---:|---:|---:|---:|---|
| different_room_sizes | 118.0 | 20.86 | 2.35% | 10.98 | 44.4 | [Gazebo](trials/safety/different_room_sizes_1796469465/gazebo_exploration_and_global.mp4) · [글로벌 경로](trials/safety/different_room_sizes_1796469465/global_planning_and_navigation.mp4) · [Nav2 최종 주행](trials/safety/different_room_sizes_1796469465/gazebo_final_navigation.mp4) · [근접 주행 궤적](trials/safety/different_room_sizes_1796469465/exploration_clearance.png) |
| map_1 | 569.9 | 77.87 | 0.00% | 14.08 | 57.2 | [Gazebo](trials/safety/map_1_1796469106/gazebo_exploration_and_global.mp4) · [글로벌 경로](trials/safety/map_1_1796469106/global_planning_and_navigation.mp4) · [Nav2 최종 주행](trials/safety/map_1_1796469106/gazebo_final_navigation.mp4) · [근접 주행 궤적](trials/safety/map_1_1796469106/exploration_clearance.png) |
| map_2 | 616.3 | 80.27 | 0.57% | 15.37 | 69.6 | [Gazebo](trials/safety/map_2_1796470602/gazebo_exploration_and_global.mp4) · [글로벌 경로](trials/safety/map_2_1796470602/global_planning_and_navigation.mp4) · [Nav2 최종 주행](trials/safety/map_2_1796470602/gazebo_final_navigation.mp4) · [근접 주행 궤적](trials/safety/map_2_1796470602/exploration_clearance.png) |
| map_3 | 351.9 | 61.49 | 3.26% | 13.43 | 52.7 | [Gazebo](trials/safety/map_3_1796470349/gazebo_exploration_and_global.mp4) · [글로벌 경로](trials/safety/map_3_1796470349/global_planning_and_navigation.mp4) · [Nav2 최종 주행](trials/safety/map_3_1796470349/gazebo_final_navigation.mp4) · [근접 주행 궤적](trials/safety/map_3_1796470349/exploration_clearance.png) |
| map_4 | 175.7 | 31.73 | 1.44% | 13.93 | 53.7 | [Gazebo](trials/safety/map_4_1796469805/gazebo_exploration_and_global.mp4) · [글로벌 경로](trials/safety/map_4_1796469805/global_planning_and_navigation.mp4) · [Nav2 최종 주행](trials/safety/map_4_1796469805/gazebo_final_navigation.mp4) · [근접 주행 궤적](trials/safety/map_4_1796469805/exploration_clearance.png) |
| mixed_rooms | 99.1 | 12.60 | 2.91% | 9.51 | 37.8 | [Gazebo](trials/safety/mixed_rooms/gazebo_exploration_and_global.mp4) · [글로벌 경로](trials/safety/mixed_rooms/global_planning_and_navigation.mp4) · [Nav2 최종 주행](trials/safety/mixed_rooms/gazebo_final_navigation.mp4) · [근접 주행 궤적](trials/safety/mixed_rooms/exploration_clearance.png) |
| turning_corridors | 126.0 | 20.24 | 2.34% | 9.45 | 36.5 | [Gazebo](trials/safety/turning_corridors/gazebo_exploration_and_global.mp4) · [글로벌 경로](trials/safety/turning_corridors/global_planning_and_navigation.mp4) · [Nav2 최종 주행](trials/safety/turning_corridors/gazebo_final_navigation.mp4) · [근접 주행 궤적](trials/safety/turning_corridors/exploration_clearance.png) |
| two_passages | 326.4 | 37.52 | 9.28% | 10.40 | 48.7 | [Gazebo](trials/safety/two_passages_1796469582/gazebo_exploration_and_global.mp4) · [글로벌 경로](trials/safety/two_passages_1796469582/global_planning_and_navigation.mp4) · [Nav2 최종 주행](trials/safety/two_passages_1796469582/gazebo_final_navigation.mp4) · [근접 주행 궤적](trials/safety/two_passages_1796469582/exploration_clearance.png) |

## 모든 시도

[지표 CSV](metrics.csv)

| 맵과 시도 | 루프 폐쇄 | 첫 90% 시간(sim초) | 마지막 지도 표본(%) | 이동(m) | 근접 거리(%) | 종료 |
|---|---|---:|---:|---:|---:|---|
| [different_room_sizes](trials/safety/different_room_sizes/finished) | 끔 | — | 4.03 | — | — | 탐색 전 속도 명령 중단 |
| [different_room_sizes_1796469465](trials/safety/different_room_sizes_1796469465/finished) | 끔 | 118.0 | 91.78 | 20.86 | 2.35 | 최종 주행 완료 |
| [map_1](trials/safety/map_1/finished) | 켬 | — | — | — | — | SLAM/카메라 준비 시간 초과 |
| [map_1_1796469106](trials/safety/map_1_1796469106/finished) | 켬 | 569.9 | 91.16 | 77.87 | 0.00 | 최종 주행 완료 |
| [map_2](trials/safety/map_2/finished) | 켬 | 368.6 | 90.48 | 61.69 | 0.21 | 실제 경과시간 한도 |
| [map_2_1796469963](trials/safety/map_2_1796469963/finished) | 켬 | — | 34.86 | 39.64 | 0.00 | 탐색 시뮬레이션 시간 한도 |
| [map_2_1796470602](trials/safety/map_2_1796470602/finished) | 켬 | 616.3 | 90.68 | 80.27 | 0.57 | 최종 주행 완료 |
| [map_3](trials/safety/map_3/finished) | 끔 | — | 85.01 | 63.59 | 2.24 | 탐색 시뮬레이션 시간 한도 |
| [map_3_1796470349](trials/safety/map_3_1796470349/finished) | 끔 | 351.9 | 93.83 | 61.49 | 3.26 | 최종 주행 완료 |
| [map_4](trials/safety/map_4/finished) | 끔 | — | — | — | — | 메모리 압박으로 정리 |
| [map_4_1796469805](trials/safety/map_4_1796469805/finished) | 끔 | 175.7 | 92.87 | 31.73 | 1.44 | 최종 주행 완료 |
| [mixed_rooms](trials/safety/mixed_rooms/finished) | 끔 | 99.1 | 93.77 | 12.60 | 2.91 | 최종 주행 완료 |
| [turning_corridors](trials/safety/turning_corridors/finished) | 끔 | 126.0 | 93.59 | 20.24 | 2.34 | 최종 주행 완료 |
| [two_passages](trials/safety/two_passages/finished) | 끔 | — | 4.91 | 0.00 | — | 실제 경과시간 한도 |
| [two_passages_1796469582](trials/safety/two_passages_1796469582/finished) | 끔 | 326.4 | 93.66 | 37.52 | 9.28 | 최종 주행 완료 |

탐색이 시작되기 전에 끝난 시도의 마지막 지도 표본은 준비 중 관측이다. 미도달 시도의 이동·근접 지표는 마지막 지도 표본까지 집계했다.
<!-- END_TRIAL_RESULTS -->


## 발표에서 강조할 관측

이번 15개 시도에서 8개 맵의 완주 영상을 모두 확보했다. 대표 완주 궤적에서 `map_1`은 569.9 sim초, 77.87m, 근접 거리 비율 0.00%였다. `two_passages`는 326.4 sim초, 37.52m, 9.28%였다. 서로 다른 구조의 맵이므로 이 차이는 각 환경에서 기록된 값으로 제시한다. 앞선 `map_4` Safety 단회 결과는 0.00%였고 이번에는 1.44%로, 같은 모드라도 실행별 결과가 달라졌다.

`map_2` 첫 시도는 90% 이후 복귀 중 wall-time 한도에 도달했고, 순차 재시도는 탐색 중 34.86%에 정체됐다. 시작 이후 `gz physics -u 2000`을 적용한 세 번째 실행은 90%를 넘기고 15.37m 글로벌 경로로 최종 주행을 마쳤다. 세 시도를 모두 CSV에 남겼으며 차이의 원인을 물리 업데이트 설정 한 가지로 분리해 검증하지 않았다.

[발표용 세 지표 비교 그래프](mode1_comparison.png) · [영상 32개 프레임 검증 CSV](videos_verified.csv) · [복구 후 녹화 스크립트 해시](recording_scripts_after_recovery.sha256) · [map_2 마지막 재실행 명령](retry_map_2_command_rate.bash)
