#!/usr/bin/env python3
"""Insert completed Safety runs into the local results and presentation documents."""
import csv
from pathlib import Path
import re

root = Path(__file__).resolve().parent
doc = root.parents[1] / "docs" / "로봇내비게이션_이론과_실험_분석.md"

with (root / "metrics.csv").open() as stream:
    rows = list(csv.DictReader(stream))

worlds = ["different_room_sizes", "map_1", "map_2", "map_3", "map_4",
          "mixed_rooms", "turning_corridors", "two_passages"]
labels = {
    "Wall-time limit reached": "실제 경과시간 한도",
    "Exploration sim-time limit reached": "탐색 시뮬레이션 시간 한도",
    "SLAM or Gazebo camera readiness timeout": "SLAM/카메라 준비 시간 초과",
    "Gazebo physics update command exited before exploration launcher started": "탐색 전 속도 명령 중단",
    "Stopped for memory pressure before sequential retry": "메모리 압박으로 정리",
    "return navigation aborted": "복귀 중단",
}


def replace_section(path, name, content):
    start, end = f"<!-- {name} -->", f"<!-- END_{name} -->"
    prior = path.read_text()
    if end in prior:
        new = re.sub(f"{re.escape(start)}.*?{re.escape(end)}",
                     lambda _: f"{start}\n{content}\n{end}", prior, flags=re.S)
    else:
        assert start in prior
        new = prior.replace(start, f"{start}\n{content}\n{end}")
    path.write_text(new)


def num(row, key, digits=1):
    return f"{float(row[key]):.{digits}f}" if row.get(key) else "—"


success = {}
for row in rows:
    if (row["mission_state"] == "MISSION_COMPLETE" and row["gazebo_video"] == "True"
            and row["global_video"] == "True"):
        success.setdefault(row["world"], row)

lines = ["## 대표 완주 영상과 지표", "",
         f"영상이 확인된 완주 맵 {len(success)}/8개. 아래는 맵별 첫 번째로 검증된 완주 기록이다.", "",
         "| 맵 | 90% 도달(sim초) | 탐색 거리(m) | 외곽 여유 0.15m 미만 이동거리 비율 | 글로벌 경로(m) | 최종 주행(sim초) | 영상과 궤적 |",
         "|---|---:|---:|---:|---:|---:|---|"]
for world in worlds:
    row = success.get(world)
    if row is None:
        continue
    sub = f"trials/safety/{row['attempt']}"
    lines.append(f"| {world} | {num(row, 'time_to_90_sim_s')} | {num(row, 'exploration_distance_m', 2)} | "
                 f"{num(row, 'near_distance_pct', 2)}% | {num(row, 'global_path_m', 2)} | "
                 f"{num(row, 'final_navigation_sim_s')} | [Gazebo]({sub}/gazebo_exploration_and_global.mp4) · "
                 f"[글로벌 경로]({sub}/global_planning_and_navigation.mp4) · "
                 f"[Nav2 최종 주행]({sub}/gazebo_final_navigation.mp4) · "
                 f"[근접 주행 궤적]({sub}/exploration_clearance.png) |")
lines += ["", "## 모든 시도", "", "[지표 CSV](metrics.csv)", "",
          "| 맵과 시도 | 루프 폐쇄 | 첫 90% 시간(sim초) | 마지막 지도 표본(%) | 이동(m) | 근접 거리(%) | 종료 |",
          "|---|---|---:|---:|---:|---:|---|"]
for row in rows:
    sub = f"trials/safety/{row['attempt']}"
    reason = "최종 주행 완료" if row["mission_state"] == "MISSION_COMPLETE" else (row["mission_error"] or row["status"])
    lines.append(f"| [{row['attempt']}]({sub}/finished) | {'켬' if row['loop_closure'] == 'True' else '끔'} | "
                 f"{num(row, 'time_to_90_sim_s')} | {num(row, 'final_coverage_pct', 2)} | "
                 f"{num(row, 'exploration_distance_m', 2)} | {num(row, 'near_distance_pct', 2)} | "
                 f"{labels.get(reason, reason)} |")
lines.append("")
lines.append("탐색이 시작되기 전에 끝난 시도의 마지막 지도 표본은 준비 중 관측이다. "
             "미도달 시도의 이동·근접 지표는 마지막 지도 표본까지 집계했다.")
replace_section(root / "README.md", "TRIAL_RESULTS", "\n".join(lines))

opening = (f"모드 1 추가 촬영에서 **{len(success)}/8개 맵**의 완주 및 영상이 확인됐다. "
           "새 촬영만으로 다른 모드와의 우열을 비교할 수 없다.")
content = [opening, "", "| 맵 | 90% 도달(sim초) | 거리(m) | 근접 이동거리 비율 | 사본 |",
           "|---|---:|---:|---:|---|"]
prefix = f"../test_videos/{root.name}"
for world in worlds:
    row = success.get(world)
    if row is None:
        continue
    sub = f"{prefix}/trials/safety/{row['attempt']}"
    content.append(f"| {world} | {num(row, 'time_to_90_sim_s')} | {num(row, 'exploration_distance_m', 2)} | "
                   f"{num(row, 'near_distance_pct', 2)}% | [궤적]({sub}/exploration_clearance.png) · "
                   f"[Gazebo]({sub}/gazebo_exploration_and_global.mp4) · [글로벌 경로]({sub}/global_planning_and_navigation.mp4) |")
content.extend(["", "성공한 영상만 고른 위 표의 도달 시간은 반복 성능의 평균이 아니다. 준비 실패와 시간 한도를 포함한 "
    f"모든 시도는 [원본 지표]({prefix}/metrics.csv)에 남겼다."])
replace_section(doc, "MODE1_BATCH_OUTCOME", "\n".join(content))
