# 맵별 탐색 비교

종료 기록 24건. 90% 도달 시간과 궤적 지표는 탐색 시작 표식부터 90% 이벤트 또는 마지막 유효 지도 표본까지 계산했다.

관측 면적은 같은 기준 지도에서 확인된 자유 공간의 순증이다. 장애물 근접 기준은 추정 외곽 여유 0.15m 미만이고 분모는 이동 중 표본이다. 누적 회전은 ±π를 보정한 각도 변화의 절댓값을 합산했다.

## different_room_sizes

| 모드 | 탐색률 % | 90% sim초 | 순증 m²/s | 거리 m | 근접 거리 % | 누적 회전 rad | 최종 주행 sim초 | 결과 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| Safety | 94.22 | 191.6 | 0.221 | 22.50 | 11.36 | 51.69 | 66.8 | 미션 완료 |
| Observation | 94.62 | 98.1 | 0.434 | 17.51 | 2.34 | 24.58 | 44.7 | 미션 완료 |
| Travel time | 93.16 | 251.8 | 0.166 | 27.83 | 4.74 | 52.25 | 68.1 | 미션 완료 |

- 가장 높은 시간당 순증 면적은 Observation의 0.434 m²/s였다.
- 가장 낮은 근접 거리 비율은 Observation의 2.343 %였다.
- 가장 적은 누적 회전은 Observation의 24.585 rad였다.

- Safety · [실행 폴더](trials/safety/different_room_sizes/) · [Gazebo 영상](trials/safety/different_room_sizes/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/safety/different_room_sizes/global_planning_and_navigation.mp4)
- Observation · [실행 폴더](trials/observation/different_room_sizes/) · [Gazebo 영상](trials/observation/different_room_sizes/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/observation/different_room_sizes/global_planning_and_navigation.mp4)
- Travel time · [실행 폴더](trials/travel_time/different_room_sizes/) · [Gazebo 영상](trials/travel_time/different_room_sizes/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/travel_time/different_room_sizes/global_planning_and_navigation.mp4)

## map_1

| 모드 | 탐색률 % | 90% sim초 | 순증 m²/s | 거리 m | 근접 거리 % | 누적 회전 rad | 최종 주행 sim초 | 결과 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| Safety | 75.80 | — | 0.155 | 58.84 | 1.39 | 172.60 | — | Exploration sim-time limit reached |
| Observation | 90.34 | 379.3 | 0.236 | 43.10 | 0.74 | 137.96 | 79.5 | 미션 완료 |
| Travel time | 49.83 | — | 0.101 | 27.99 | 1.66 | 166.33 | — | Exploration sim-time limit reached |

- Safety · [실행 폴더](trials/safety/map_1/) · [Gazebo 영상](trials/safety/map_1/gazebo_exploration_and_global.mp4)
- Observation · [실행 폴더](trials/observation/map_1/) · [Gazebo 영상](trials/observation/map_1/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/observation/map_1/global_planning_and_navigation.mp4)
- Travel time · [실행 폴더](trials/travel_time/map_1/) · [Gazebo 영상](trials/travel_time/map_1/gazebo_exploration_and_global.mp4)

## map_2

| 모드 | 탐색률 % | 90% sim초 | 순증 m²/s | 거리 m | 근접 거리 % | 누적 회전 rad | 최종 주행 sim초 | 결과 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| Safety | 72.86 | — | 0.144 | 65.94 | 0.71 | 154.65 | — | Exploration sim-time limit reached |
| Observation | 90.04 | 245.9 | 0.351 | 34.78 | 0.80 | 85.41 | 66.0 | 미션 완료 |
| Travel time | 78.43 | — | 0.155 | 41.39 | 2.49 | 116.20 | — | Exploration sim-time limit reached |

- Safety · [실행 폴더](trials/safety/map_2/) · [Gazebo 영상](trials/safety/map_2/gazebo_exploration_and_global.mp4)
- Observation · [실행 폴더](trials/observation/map_2/) · [Gazebo 영상](trials/observation/map_2/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/observation/map_2/global_planning_and_navigation.mp4)
- Travel time · [실행 폴더](trials/travel_time/map_2/) · [Gazebo 영상](trials/travel_time/map_2/gazebo_exploration_and_global.mp4)

## map_3

| 모드 | 탐색률 % | 90% sim초 | 순증 m²/s | 거리 m | 근접 거리 % | 누적 회전 rad | 최종 주행 sim초 | 결과 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| Safety | 91.79 | 444.7 | 0.196 | 61.03 | 1.36 | 128.77 | 69.7 | 미션 완료 |
| Observation | 91.57 | 258.3 | 0.336 | 46.05 | 0.64 | 73.76 | 65.0 | 미션 완료 |
| Travel time | 82.03 | — | 0.160 | 46.44 | 5.18 | 138.00 | — | Exploration sim-time limit reached |

- 가장 높은 시간당 순증 면적은 Observation의 0.336 m²/s였다.
- 가장 낮은 근접 거리 비율은 Observation의 0.639 %였다.
- 가장 적은 누적 회전은 Observation의 73.761 rad였다.

- Safety · [실행 폴더](trials/safety/map_3/) · [Gazebo 영상](trials/safety/map_3/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/safety/map_3/global_planning_and_navigation.mp4)
- Observation · [실행 폴더](trials/observation/map_3/) · [Gazebo 영상](trials/observation/map_3/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/observation/map_3/global_planning_and_navigation.mp4)
- Travel time · [실행 폴더](trials/travel_time/map_3/) · [Gazebo 영상](trials/travel_time/map_3/gazebo_exploration_and_global.mp4)

## map_4

| 모드 | 탐색률 % | 90% sim초 | 순증 m²/s | 거리 m | 근접 거리 % | 누적 회전 rad | 최종 주행 sim초 | 결과 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| Safety | 92.26 | 271.1 | 0.154 | 38.17 | 0.00 | 67.90 | 54.6 | 미션 완료 |
| Observation | 91.78 | 179.9 | 0.232 | 31.09 | 0.27 | 50.80 | 63.8 | 미션 완료 |
| Travel time | 91.84 | 381.8 | 0.109 | 37.73 | 0.75 | 89.03 | 72.8 | 미션 완료 |

- 가장 높은 시간당 순증 면적은 Observation의 0.232 m²/s였다.
- 가장 낮은 근접 거리 비율은 Safety의 0.000 %였다.
- 가장 적은 누적 회전은 Observation의 50.798 rad였다.

- Safety · [실행 폴더](trials/safety/map_4/) · [Gazebo 영상](trials/safety/map_4/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/safety/map_4/global_planning_and_navigation.mp4)
- Observation · [실행 폴더](trials/observation/map_4/) · [Gazebo 영상](trials/observation/map_4/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/observation/map_4/global_planning_and_navigation.mp4)
- Travel time · [실행 폴더](trials/travel_time/map_4/) · [Gazebo 영상](trials/travel_time/map_4/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/travel_time/map_4/global_planning_and_navigation.mp4)

## mixed_rooms

| 모드 | 탐색률 % | 90% sim초 | 순증 m²/s | 거리 m | 근접 거리 % | 누적 회전 rad | 최종 주행 sim초 | 결과 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| Safety | 91.19 | 218.3 | 0.191 | 19.96 | 6.61 | 60.03 | 43.9 | 미션 완료 |
| Observation | 91.09 | 63.4 | 0.659 | 9.34 | 0.16 | 21.51 | 41.4 | 미션 완료 |
| Travel time | 91.37 | 261.1 | 0.160 | 24.18 | 4.26 | 48.92 | — | return navigation aborted |

- 가장 높은 시간당 순증 면적은 Observation의 0.659 m²/s였다.
- 가장 낮은 근접 거리 비율은 Observation의 0.164 %였다.
- 가장 적은 누적 회전은 Observation의 21.511 rad였다.

- Safety · [실행 폴더](trials/safety/mixed_rooms/) · [Gazebo 영상](trials/safety/mixed_rooms/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/safety/mixed_rooms/global_planning_and_navigation.mp4)
- Observation · [실행 폴더](trials/observation/mixed_rooms/) · [Gazebo 영상](trials/observation/mixed_rooms/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/observation/mixed_rooms/global_planning_and_navigation.mp4)
- Travel time · [실행 폴더](trials/travel_time/mixed_rooms/) · [Gazebo 영상](trials/travel_time/mixed_rooms/gazebo_exploration_and_global.mp4)

## turning_corridors

| 모드 | 탐색률 % | 90% sim초 | 순증 m²/s | 거리 m | 근접 거리 % | 누적 회전 rad | 최종 주행 sim초 | 결과 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| Safety | 91.82 | 168.9 | 0.111 | 20.89 | 10.42 | 45.81 | 36.6 | 미션 완료 |
| Observation | 7.25 | — | 0.000 | 0.00 | — | 0.00 | — | Exploration sim-time limit reached |
| Travel time | 91.81 | 188.4 | 0.100 | 20.48 | 6.07 | 42.94 | 49.4 | 미션 완료 |

- 가장 높은 시간당 순증 면적은 Safety의 0.111 m²/s였다.
- 가장 낮은 근접 거리 비율은 Travel time의 6.066 %였다.
- 가장 적은 누적 회전은 Travel time의 42.939 rad였다.

- Safety · [실행 폴더](trials/safety/turning_corridors/) · [Gazebo 영상](trials/safety/turning_corridors/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/safety/turning_corridors/global_planning_and_navigation.mp4)
- Observation · [실행 폴더](trials/observation/turning_corridors/) · [Gazebo 영상](trials/observation/turning_corridors/gazebo_exploration_and_global.mp4)
- Travel time · [실행 폴더](trials/travel_time/turning_corridors/) · [Gazebo 영상](trials/travel_time/turning_corridors/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/travel_time/turning_corridors/global_planning_and_navigation.mp4)

## two_passages

| 모드 | 탐색률 % | 90% sim초 | 순증 m²/s | 거리 m | 근접 거리 % | 누적 회전 rad | 최종 주행 sim초 | 결과 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| Safety | 84.01 | — | 0.076 | 32.60 | 11.82 | 101.33 | — | Exploration sim-time limit reached |
| Observation | 91.90 | 232.0 | 0.174 | 26.01 | 6.97 | 67.29 | 65.1 | 미션 완료 |
| Travel time | 84.31 | — | 0.076 | 31.69 | 7.32 | 113.54 | — | Exploration sim-time limit reached |

- Safety · [실행 폴더](trials/safety/two_passages/) · [Gazebo 영상](trials/safety/two_passages/gazebo_exploration_and_global.mp4)
- Observation · [실행 폴더](trials/observation/two_passages/) · [Gazebo 영상](trials/observation/two_passages/gazebo_exploration_and_global.mp4) · [글로벌 경로 영상](trials/observation/two_passages/global_planning_and_navigation.mp4)
- Travel time · [실행 폴더](trials/travel_time/two_passages/) · [Gazebo 영상](trials/travel_time/two_passages/gazebo_exploration_and_global.mp4)
