# Frontier 탐색 발표 자료

> CSV·그림은 저장소에서 열 수 있습니다. MP4 링크는 녹화가 저장된 로컬 작업 공간에서 열립니다.
## 실험 조건

- 동일 소스 커밋 `4463463`, TurtleBot3 Burger, 같은 시작 위치 및 방향, 같은 월드와 기준 지도, SmacPlanner2D 및 Regulated Pure Pursuit. SLAM 루프 폐쇄는 세 모드 모두 비활성화했다. [공통 YAML](shared.yaml)
- 물리 업데이트 목표 `gz physics -u 2000`. 기본 물리 스텝은 그대로 사용했다. 각 시도의 `physics.log`에 시작 시 실측 실시간 배율을 기록했다. 카메라 렌더링과 동시 실행 부하로 실제 배율은 달라질 수 있어 주행 성능은 시뮬레이션 시간으로 비교했다.
- 각 맵에 Safety, Observation, Travel Time C를 한 번씩 실행한다. 90%에 도달하면 최종 경로를 먼저 확인한다. 미도달 탐색의 공통 제한은 480 시뮬레이션초이며 별도의 480초 wall-time 실행 한도가 있다. 초기 카메라·SLAM 준비 실패와 두 시간 제한 사유는 성공 결과와 구분한다.
- 공통 후보 최소 거리 0.35m와 통과 cost 임계 99를 사용했다. 실제 후보 생성, 후보 검증, 실패 복구에는 모드별 차이가 있다. 이번 배치는 지도마다 모드별 한 차례의 관측이므로 분산이나 통계적 우위를 추정할 수 없다.

## 발표에 사용할 그림

| 방식 | 후보 점수 및 해석 | 그림 |
|---|---|---|
| Safety | 모델의 격자 탐색 경로에서 길이와 근접 비용을 합산한다. 각 구간 비용은 `Δs × [w_d + w_c × (1 − clamp(d/d_pref, 0, 1))²]`이다. `d`는 점유 셀까지의 중심 여유다. 비교 배치에서 `w_d=1, w_c=2, d_pref=0.50m`를 썼다. 회귀 예시는 `w_c=3, d_pref=0.80m` 조건이며 A의 길이 2.60m·근접비용 1.45·합계 4.05와 B의 3.10m·0.00·3.10 중 B를 선택한다. | [경로와 근접 페널티](figures/01_safety.png) |
| Observation | 2.5m 범위, 360° 시야, 5° 간격의 광선을 가상 관측 위치에서 쏜다. 점유값 50 이상에서 광선이 멈춘다. 각 미탐색 셀을 한 번만 세어 셀 면적을 곱한다. `2 × 예상면적 / 2.5² − 거리 / 2.5 − 1.5 × 장애물비용`이 큰 점이 유리하다. 장애물비용은 알려진 주변 cost 셀의 차단 비율 70%와 정규화 평균 cost 30%다. 예시의 A는 0셀, 개구부가 보이는 B는 851셀(2.13m²)이다. | [두 관측 위치](figures/02_observation.png) |
| Travel Time C | 현재 헤딩과 첫 경로 구간 방향의 차이, 이후 구간별 방향 차이를 ±π로 정규화한다. 시간은 `∑ 직선·곡선 Δt + ∑ 제자리 회전 Δt`다. 모델 한도는 0.30m/s, 1.0rad/s, 0.60m/s², 3.2rad/s²다. 곡선에서는 곡률에 따라 가능한 선속도와 가속도를 낮춘다. 동일 길이 1m의 모델 예시는 초기 90° 회전 5.72초와 곧바로 전진 3.83초를 비교한다. 실제 최종 미션에서 사용하는 주행 제어와 고정 목표는 공통이다. | [현재 방향과 두 후보](figures/03_heading.png) |

정지 상태에서 출발해 정지 상태로 끝나는 예시에서 각 축의 가감속을 대칭으로 둔다. 충분히 긴 구간은 속도 상한까지 도달하므로 직선 시간은 `L/v_max + v_max/a`이고 회전 시간은 `|Δθ|/ω_max + ω_max/α_max`이다. 상한에 못 미치는 짧은 구간은 각각 `2√(L/a)`, `2√(|Δθ|/α_max)`다. 1m 직선은 3.83초, 90° 회전은 1.88초다. 여러 구간에서는 진입 속도와 곡률을 포함한 연속 모델을 사용한다.

## 실제 모드 2 관측 전후

별도 Gazebo 진단에서 목표 전송 전 지도와 목표 0.22m 이내에 진입해 수신한 지도를 비교했다. 같은 지도 좌표계에 두 지도를 투영하고 목표 2.5m 이내의 미지→기지 변화를 집계했다. 실제 관측은 이동 중 얻은 정보도 포함한다. 예상 영역은 저장된 목표의 자세로 광선을 재현한 값이고, 알고리즘 내부에서 점수화할 때 사용한 후보 헤딩과 광선 각도 간격이 다를 수 있다. 실제 가림·지도 정합·센서 거리 오차로 결과가 달라질 수 있다.

- 첫 목표에서 예상 353셀(0.88m²), 실제 35셀(0.09m²), 겹친 셀 16개. [비교 그림](figures/04_observation_target_1.png)
- 두 번째 목표에서 예상 1,519셀(3.80m²), 실제 530셀(1.33m²), 겹친 셀 220개. [비교 그림](figures/04_observation_target_2.png)

## 실험 결과 읽는 법

- [시도별 결과](attempts.md), [원시 지표 CSV](metrics.csv), [8개 맵 탐색률 곡선](coverage_curves.png)
- 관측 순증 면적은 탐색 시작과 관측 종료 사이에 기준 지도의 자유 공간으로 확인된 면적 차이다. 첫 90% 이벤트를 기준으로 면적과 탐색 거리·회전을 집계한다. 목표 미도달은 마지막 지도 표본까지 집계하고, 도달 시간 칸은 비워 둔다.
- 근접 거리는 기준 지도 점유 셀까지의 중심 거리에 원형 발자국 반경 0.10m를 뺀 추정치다. 이동 중 외곽 여유가 **0.15m 미만**인 거리와 시간을 각각 전체 이동 거리와 시간으로 나눈다. 지도 격자와 odom 정렬의 오차를 포함한다.
- 누적 회전량은 표본 사이 yaw 변화량을 ±π로 정규화한 뒤 절댓값을 합산한다. 정지에 가까운 속도 0.02m/s 미만에서 0.10rad/s 이상 회전한 시간을 제자리 회전으로 별도 기록한다. Nav2의 글로벌 경로 계산 시간과 실제 최종 주행시간도 별도 열로 제공한다.
- `gazebo_exploration_and_global.mp4`는 Gazebo 고정식 상부 카메라 영상이다. `global_planning_and_navigation.mp4`는 SLAM 지도 위에 실제 계획 결과와 주행 궤적을 함께 보여준다. 플래너 내부 격자 확장은 수 ms에 이루어지므로 영상은 계산 결과가 발행된 시점부터 보여준다. 최종 경로 미생성은 지표에 표시되며 해당 시도에는 최종 주행 영상이 없다.
- 처음 3개 병렬 실행은 렌더링 부하로 준비 시간 한도에 걸려 `matrix/`에 별도로 보존했다. 재실행은 렌더링 스레드를 제한하고 두 실행의 시작 시차를 두었다. 비교 표는 `trials/`를 사용한다.

## 본 비교 집계

8개 맵 × 3개 모드의 24개 시도를 종료했다. 16건이 탐색 90%에 도달했고 15건이 최종 주행까지 완료했다. 한 건은 탐색 후 복귀 단계에서 Nav2가 경로 생성을 거부했다. 나머지 8건은 시뮬레이션 시간 한도에서 탐색을 종료했다. 8개 맵 모두 최소 한 건의 성공한 최종 글로벌 경로 영상이 있다.

| 모드 | 90% 탐색 도달 | 최종 주행 완료 | 대표 결과 |
|---|---:|---:|---|
| Safety | 5/8 | 5/8 | map_4에서 외곽 추정 여유 0.15m 미만인 이동거리가 0.00%였다. Observation은 0.27%, Travel Time은 0.75%였다. 같은 맵에서 Safety의 90% 시간은 271.1초로 Observation의 179.9초보다 길었다. |
| Observation | 7/8 | 7/8 | mixed_rooms에서 90%까지 63.4초, 순증 관측 면적 0.659m²/s를 기록했다. Safety는 218.3초·0.191m²/s, Travel Time은 261.1초·0.160m²/s였다. turning_corridors에서는 7.25%에서 시간 제한에 도달했다. |
| Travel Time C | 4/8 | 3/8 | turning_corridors에서 Safety보다 누적 회전이 45.81→42.94rad, 제자리 회전이 37.37→34.88초로 줄었다. 같은 실행의 90% 도달 시간은 168.9→188.4초였다. |

가속을 적용한 각 실행의 초기 실시간 배율 중앙값은 0.575–1.970 범위였다. 최종 미션은 공통 Nav2 컨트롤러와 고정 목적지를 사용하므로 최종 주행시간에는 선택기가 탐색 중 만든 지도와 재계획의 차이도 포함된다.

### 맵별 대표 영상

| 맵 | 실제 Gazebo 탐색·주행 | 글로벌 경로와 실제 주행 |
|---|---|---|
| different_room_sizes | [Gazebo](trials/observation/different_room_sizes/gazebo_exploration_and_global.mp4) | [경로 영상](trials/observation/different_room_sizes/global_planning_and_navigation.mp4) |
| map_1 | [Gazebo](trials/observation/map_1/gazebo_exploration_and_global.mp4) | [경로 영상](trials/observation/map_1/global_planning_and_navigation.mp4) |
| map_2 | [Gazebo](trials/observation/map_2/gazebo_exploration_and_global.mp4) | [경로 영상](trials/observation/map_2/global_planning_and_navigation.mp4) |
| map_3 | [Gazebo](trials/observation/map_3/gazebo_exploration_and_global.mp4) | [경로 영상](trials/observation/map_3/global_planning_and_navigation.mp4) |
| map_4 | [Gazebo](trials/safety/map_4/gazebo_exploration_and_global.mp4) | [경로 영상](trials/safety/map_4/global_planning_and_navigation.mp4) |
| mixed_rooms | [Gazebo](trials/observation/mixed_rooms/gazebo_exploration_and_global.mp4) | [경로 영상](trials/observation/mixed_rooms/global_planning_and_navigation.mp4) |
| turning_corridors | [Gazebo](trials/travel_time/turning_corridors/gazebo_exploration_and_global.mp4) | [경로 영상](trials/travel_time/turning_corridors/global_planning_and_navigation.mp4) |
| two_passages | [Gazebo](trials/observation/two_passages/gazebo_exploration_and_global.mp4) | [경로 영상](trials/observation/two_passages/global_planning_and_navigation.mp4) |


## map_2 추가 재시험

별도로 루프 폐쇄를 활성화하고 Safety 기본 런처 설정과 600 시뮬레이션초 탐색 한도로 재실행했다. 570.4초에 90.85%에 도달했으며 15.54m 글로벌 경로와 62.2초 최종 주행을 기록했다. 근접 거리 비율은 1.61%, 누적 회전은 128.27rad였다. 이 실행은 본 비교 24건과 조건이 다르다. [추가 지표 CSV](supplemental_map_2.csv) · [Gazebo 영상](map_2_video_retry/map_2/gazebo_exploration_and_global.mp4) · [경로 영상](map_2_video_retry/map_2/global_planning_and_navigation.mp4)

[비디오 검증 목록](videos.csv)
