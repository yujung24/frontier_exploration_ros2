"""Populate the analysis tables from the saved batches."""
import csv
import statistics
from pathlib import Path

root = Path(__file__).resolve().parent
old = root.parent / "presentation_20261203"
report = root.parent.parent / "docs" / "로봇내비게이션_이론과_실험_분석.md"
modes = {"safety": "① Safety", "observation": "② Observation", "travel_time": "③ Travel Time C"}


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def num(row, key, n=1):
    return f"{float(row[key]):.{n}f}" if row.get(key) else "—"


def outcome(row):
    if row["mission_state"] == "MISSION_COMPLETE":
        return "완료"
    if row["mission_error"]:
        return {"return navigation aborted": "복귀 실패"}.get(row["mission_error"], row["mission_error"])
    if row["status"] == "Exploration sim-time limit reached":
        return "탐색 시간 한도"
    if row["status"] == "Frontiers exhausted below target":
        return "후보 소진"
    return row["status"]


baseline = read(old / "metrics.csv")
repeat = read(root / "metrics.csv")
span = ["### 선행 맵별 결과 · 모드별 1회", "",
        "| 맵 | 모드 | 90% 도달 | 90% 시간(sim초) | 탐색 거리(m) | 최종 탐색률(%) | 종료 | 원본 |",
        "|---|---|---:|---:|---:|---:|---|---|"]
for row in baseline:
    mode = row["mode"]
    world = row["world"]
    reached = "1/1" if row["coverage_90_reached"] == "True" else "0/1"
    run = f"../test_videos/{old.name}/trials/{mode}/{row['attempt']}"
    span.append(f"| {world} | {modes[mode]} | {reached} | {num(row, 'time_to_90_sim_s')} | "
                f"{num(row, 'exploration_distance_m', 2)} | {num(row, 'final_coverage_pct', 2)} | "
                f"{outcome(row)} | [지도 CSV]({run}/coverage_series.csv) · [선택 로그]({run}/explore.log) |")
span.extend(["", "미도달의 탐색 거리는 목표까지의 거리가 아니라 마지막 표본까지 이동한 거리다. "
             "[전체 지표와 원본 폴더](../test_videos/presentation_20261203/metrics.csv)에는 근접 시간·거리, 회전, "
             "마지막 주행 시간과 종료 사유도 기록했다."])

fresh = ["### 이번 mixed_rooms 순차 재실행 · 모드별 1회", "",
         "같은 스폰과 가중치에서 다른 ROS 도메인으로 새로 시작했다. [새 배치 지표 CSV](../test_videos/"
         f"{root.name}/metrics.csv) · [실행 콘솔](../test_videos/{root.name}/batch.log) · "
         f"[CTest](../test_videos/{root.name}/ctest.log)", "",
         "| 모드 | 90% 시간(sim초) | 탐색률(%) | 이동(m) | 근접 거리(%) | 순증 면적(m²/s) | 누적 회전(rad) | 종료 및 최종 주행(sim초) | 원본 |",
         "|---|---:|---:|---:|---:|---:|---:|---|---|"]
for row in repeat:
    mode = row["mode"]
    run = f"../test_videos/{root.name}/trials/{mode}/{row['attempt']}"
    fresh.append(f"| {modes[mode]} | {num(row, 'time_to_90_sim_s')} | {num(row, 'final_coverage_pct', 2)} | "
                 f"{num(row, 'exploration_distance_m', 2)} | {num(row, 'near_distance_pct', 2)} | "
                 f"{num(row, 'area_per_sim_s_m2', 3)} | {num(row, 'exploration_abs_turn_rad', 2)} | "
                 f"{outcome(row)} / {num(row, 'final_navigation_sim_s')} | "
                 f"[지도 CSV]({run}/coverage_series.csv) · [선택 로그]({run}/explore.log) |")

fresh += ["", "![같은 mixed_rooms의 두 배치 탐색률](../test_videos/"
          f"{root.name}/mixed_rooms_coverage.png)", "",
          "**대표 맵 두 시도의 기술통계.** 동일한 맵·가중치·SLAM 옵션을 쓴 선행 1회와 이번 1회를 함께 보되, "
          "실행 부하가 달랐다. 평균과 표본 표준편차는 해당 지표를 측정한 시도에서만 계산했다.", "",
          "| 모드 | 90% 도달 | 90% 도달 시간 평균 ± 표준편차(sim초) | 90%까지 거리 평균 ± 표준편차(m) |",
          "|---|---:|---:|---:|"]
for mode in modes:
    pair = [row for row in baseline + repeat if row["world"] == "mixed_rooms" and row["mode"] == mode]
    eligible = [row for row in pair if row["coverage_90_reached"] == "True"]
    def stats(key):
        obs = [float(row[key]) for row in eligible if row.get(key)]
        if len(obs) > 1:
            return f"{statistics.mean(obs):.2f} ± {statistics.stdev(obs):.2f} (n={len(obs)})"
        if obs:
            return f"{obs[0]:.2f} (n=1)"
        return "미측정"
    fresh.append(f"| {modes[mode]} | {len(eligible)}/{len(pair)} | {stats('time_to_90_sim_s')} | "
                 f"{stats('exploration_distance_m')} |")
text = report.read_text()
for placeholder, data in (("<!-- BASELINE_TABLE -->", span), ("<!-- NEW_RUN_RESULTS -->", fresh)):
    assert placeholder in text, f"Missing section marker {placeholder}"
    text = text.replace(placeholder, "\n".join(data))
report.write_text(text)
