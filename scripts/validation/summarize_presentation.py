#!/usr/bin/env python3
"""Export per-attempt metrics and coverage curves from the presentation batch."""
import argparse
import csv
import json
import math
import statistics
from pathlib import Path

MODES = {"safety": ("Safety", "#2673A6"), "observation": ("Observation", "#147B56"),
         "travel_time": ("Travel time", "#B95318")}


def read_json(path):
    return json.loads(path.read_text()) if path.is_file() else {}


def csv_rows(path):
    if path.is_file():
        with path.open(newline="") as stream:
            yield from csv.DictReader(stream)


def value(path, fallback):
    return path.read_text().strip() if path.is_file() else fallback


def sample_motion(folder, start, end):
    points = (
        tuple(float(row[key]) for key in ("sim_s", "odom_x_m", "odom_y_m", "clearance_m", "yaw_rad"))
        for row in csv_rows(folder / "clearance_trace.csv")
        if row.get("yaw_rad") and start <= float(row["sim_s"]) <= end
    )
    previous = next(points, None)
    distance = rotation = moving_time = moving_m = near_time = near_m = pivot = 0.0
    clearances = []
    intervals = 0
    for current in points:
        t, x, y, clearance, yaw = previous
        dt = current[0] - t
        step = math.hypot(current[1] - x, current[2] - y)
        turn = abs(math.remainder(current[4] - yaw, math.tau))
        previous = current
        if not 0 < dt <= 0.25 or step > dt * 0.6:
            continue
        intervals += 1
        distance += step
        rotation += turn
        if turn / dt >= 0.10 and step / dt < 0.02:
            pivot += dt
        if step / dt >= 0.02:
            moving_time += dt
            moving_m += step
            clearances.append(clearance)
            if clearance < 0.15:
                near_time += dt
                near_m += step
    return {
        "exploration_distance_m": distance if intervals else None,
        "exploration_abs_turn_rad": rotation if intervals else None,
        "pivot_time_sim_s": pivot if intervals else None,
        "near_time_pct": 100 * near_time / moving_time if moving_time else None,
        "near_distance_pct": 100 * near_m / moving_m if moving_m else None,
        "min_clearance_m": min(clearances) if clearances else None,
        "mean_clearance_m": statistics.mean(clearances) if clearances else None,
    }


def summarize(folder, world, resolution):
    mode = folder.parent.name
    coverage = read_json(folder / "coverage.json")
    mission = read_json(folder / "mission.json")
    navigation = mission.get("navigation", {})
    series = [(float(row["ros_seconds"]), int(row["explored_cells"]), float(row["coverage"]))
              for row in csv_rows(folder / "coverage_series.csv") if row.get("coverage")]
    start = float(value(folder / "exploration_start_ros", series[0][0] if series else "0"))
    baseline = next((cells for t, cells, _ in reversed(series) if t <= start), series[0][1] if series else 0)
    reached = coverage.get("reason") == "target_reached"
    elapsed = max(0.0, (series[-1][0] if series else start) - start)
    motion = sample_motion(folder, start, start + elapsed)
    area = (series[-1][1] - baseline) * resolution**2 if series and elapsed else None
    distance = motion["exploration_distance_m"]
    logs = value(folder / "explore.log", "")
    goal_count = sum(logs.count(label) for label in (
        "Sending frontier goal (", "Sending updated frontier goal (", "Travel-time selected goal:"
    ))
    factors = []
    for line in value(folder / "physics.log", "").splitlines():
        fields = line.split(",")
        if len(fields) >= 4 and fields[-1].strip() == "F":
            try:
                factors.append(float(fields[0]))
            except ValueError:
                continue
    row = {
        "world": world,
        "mode": mode,
        "attempt": folder.name,
        "status": value(folder / "finished", "In progress"),
        "coverage_90_reached": reached,
        "final_coverage_pct": 100 * series[-1][2] if series else None,
        "peak_coverage_pct": 100 * max(item[2] for item in series) if series else None,
        "time_to_90_sim_s": elapsed if reached else None,
        "observed_exploration_sim_s": elapsed if series and elapsed else None,
        "goal_dispatches_in_run": goal_count,
        "net_observed_area_m2": area,
        "area_per_sim_s_m2": area / elapsed if area is not None and elapsed else None,
        "area_per_meter_m2": area / distance if area is not None and distance else None,
        **motion,
        "near_clearance_threshold_m": 0.15,
        "startup_rtf": statistics.median(factors) if factors else None,
        "mission_state": mission.get("state", ""),
        "mission_error": mission.get("error", ""),
        "return_success": navigation.get("return", {}).get("success"),
        "plan_success": navigation.get("global_plan", {}).get("success"),
        "global_path_m": navigation.get("global_plan", {}).get("path_length_m"),
        "global_planner_s": navigation.get("global_plan", {}).get("planning_time_s"),
        "global_plan_request_wall_s": navigation.get("global_plan", {}).get("request_elapsed_wall_s"),
        "route_check_attempts": len(navigation.get("route_check", {}).get("attempts", [])) if mission else None,
        "final_navigation_sim_s": navigation.get("final", {}).get("elapsed_sim_s"),
        "final_navigation_success": navigation.get("final", {}).get("success"),
        "gazebo_video": (folder / "gazebo_exploration_and_global.mp4").stat().st_size > 64
        if (folder / "gazebo_exploration_and_global.mp4").exists() else False,
        "global_video": (folder / "global_planning_and_navigation.mp4").stat().st_size > 64
        if (folder / "global_planning_and_navigation.mp4").exists() else False,
    }
    return row, [(t - start, ratio * 100) for t, _, ratio in series if t >= start]


def plot_curves(curves, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 4, figsize=(15, 7), sharex=True, sharey=True, layout="constrained")
    for ax, (world, trials) in zip(axes.flat, curves.items()):
        ax.set_title(world.replace("_", " "))
        ax.axhline(90, ls="--", lw=1, color="0.45")
        for mode, series in trials:
            if series:
                x, y = zip(*series)
                ax.plot(x, y, color=MODES[mode][1], lw=1.6)
                ax.scatter(x[-1], y[-1], color=MODES[mode][1], s=11)
        ax.set_ylim(0, 102)
        ax.grid(alpha=0.2)
    for mode, (label, color) in MODES.items():
        axes.flat[0].plot([], [], label=label, color=color)
    axes.flat[0].legend(loc="lower right", frameon=False, fontsize=8)
    fig.supxlabel("Simulated seconds since exploration started")
    fig.supylabel("Mapped reference free space (%)")
    fig.savefig(output, dpi=190)
    plt.close(fig)



def write_report(rows, path):
    def number(row, field, digits=2):
        result = row[field]
        return f"{result:.{digits}f}" if result is not None else "—"

    lines = [
        "# 맵별 탐색 비교",
        "",
        f"종료 기록 {len(rows)}건. 90% 도달 시간과 궤적 지표는 탐색 시작 표식부터 "
        "90% 이벤트 또는 마지막 유효 지도 표본까지 계산했다.",
        "",
        "관측 면적은 같은 기준 지도에서 확인된 자유 공간의 순증이다. 장애물 근접 기준은 "
        "추정 외곽 여유 0.15m 미만이고 분모는 이동 중 표본이다. 누적 회전은 "
        "±π를 보정한 각도 변화의 절댓값을 합산했다.",
    ]
    worlds = dict.fromkeys(row["world"] for row in rows)
    for world in worlds:
        trials = [row for row in rows if row["world"] == world]
        lines += [
            "", f"## {world}", "",
            "| 모드 | 탐색률 % | 90% sim초 | 순증 m²/s | 거리 m | 근접 거리 % | 누적 회전 rad | 최종 주행 sim초 | 결과 |",
            "|---|---:|---:|---:|---:|---:|---:|---:|---|",
        ]
        for row in trials:
            outcome = "미션 완료" if row["mission_state"] == "MISSION_COMPLETE" else (
                row["mission_error"] or row["status"]
            )
            cells = [MODES[row["mode"]][0], number(row, "final_coverage_pct"),
                     number(row, "time_to_90_sim_s", 1), number(row, "area_per_sim_s_m2", 3),
                     number(row, "exploration_distance_m"), number(row, "near_distance_pct"),
                     number(row, "exploration_abs_turn_rad"), number(row, "final_navigation_sim_s", 1),
                     outcome.replace("|", "／")]
            lines.append("| " + " | ".join(cells) + " |")
        reached = [row for row in trials if row["coverage_90_reached"]]
        if len(reached) >= 2:
            lines.append("")
            for key, label, choose, unit in (
                ("area_per_sim_s_m2", "가장 높은 시간당 순증 면적", max, "m²/s"),
                ("near_distance_pct", "가장 낮은 근접 거리 비율", min, "%"),
                ("exploration_abs_turn_rad", "가장 적은 누적 회전", min, "rad"),
            ):
                eligible = [row for row in reached if row[key] is not None]
                if len(eligible) >= 2:
                    winner = choose(eligible, key=lambda row: row[key])
                    lines.append(f"- {label}은 {MODES[winner['mode']][0]}의 "
                                 f"{number(winner, key, 3)} {unit}였다.")
        lines.append("")
        for row in trials:
            link = f"trials/{row['mode']}/{row['attempt']}"
            files = [f"[실행 폴더]({link}/)"]
            if row["gazebo_video"]:
                files.append(f"[Gazebo 영상]({link}/gazebo_exploration_and_global.mp4)")
            if row["global_video"]:
                files.append(f"[글로벌 경로 영상]({link}/global_planning_and_navigation.mp4)")
            lines.append("- " + MODES[row["mode"]][0] + " · " + " · ".join(files))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    import yaml

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path)
    parser.add_argument("reference_maps", type=Path)
    args = parser.parse_args()
    rows = []
    curves = {}
    for reference in sorted(args.reference_maps.glob("*.yaml")):
        world = reference.stem
        resolution = yaml.safe_load(reference.read_text())["resolution"]
        trials = curves.setdefault(world, [])
        for mode in MODES:
            for folder in sorted((args.batch / "trials" / mode).glob(f"{world}*")):
                if not folder.is_dir() or not (folder / "finished").is_file():
                    continue
                row, series = summarize(folder, world, resolution)
                rows.append(row)
                trials.append((mode, series))
    if not rows:
        parser.error("No finished trial found")
    with (args.batch / "metrics.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    plot_curves(curves, args.batch / "coverage_curves.png")
    write_report(rows, args.batch / "attempts.md")


if __name__ == "__main__":
    main()
