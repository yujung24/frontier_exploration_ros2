#!/usr/bin/env python3
"""Compare exploration-window clearance using recorded odometry and coverage."""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean, quantiles


def summarize(folder, near_threshold):
    start = float((folder / "exploration_start_ros").read_text())
    coverage_file = folder / "coverage.json"
    coverage = json.loads(coverage_file.read_text()) if coverage_file.exists() else {}
    with (folder / "coverage_series.csv").open(newline="") as stream:
        last = list(csv.DictReader(stream))[-1]
    end = coverage.get("first_reached_at_ros_seconds", float(last["ros_seconds"]))
    reached = coverage.get("reason") == "target_reached"
    with (folder / "clearance_trace.csv").open(newline="") as stream:
        samples = [
            tuple(float(row[key]) for key in ("sim_s", "odom_x_m", "odom_y_m", "clearance_m"))
            for row in csv.DictReader(stream) if start <= float(row["sim_s"]) <= end
        ]
    elapsed = distance = near_time = near_distance = 0.0
    moving_clearance = []
    for first, second in zip(samples, samples[1:]):
        t, x, y, clearance = first
        dt = second[0] - t
        step = math.hypot(x - second[1], y - second[2])
        if not 0 < dt <= .25 or step/dt < .02 or step/dt > .6:
            continue
        distance += step
        elapsed += dt
        moving_clearance.append(clearance)
        if clearance < near_threshold:
            near_time += dt
            near_distance += step
    return {
        "run": f"{folder.parent.name}/{folder.name}",
        "target_reached": reached,
        "final_coverage_pct": round(100 * coverage.get("coverage", float(last["coverage"])), 2),
        "time_to_90_sim_s": round(end - start, 2) if reached else "",
        "observed_sim_s": round(end - start, 2),
        "moving_distance_m": round(distance, 3),
        "near_threshold_m": near_threshold,
        "min_moving_clearance_m": round(min(moving_clearance), 3) if moving_clearance else "",
        "mean_moving_clearance_m": round(mean(moving_clearance), 3) if moving_clearance else "",
        "p05_moving_clearance_m": round(quantiles(moving_clearance, n=20)[0], 3)
        if len(moving_clearance) > 1 else "",
        "near_moving_time_pct": round(100 * near_time / elapsed, 2) if elapsed else "",
        "near_moving_distance_pct": round(100 * near_distance / distance, 2) if distance else "",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--near-threshold", type=float, default=.15)
    args = parser.parse_args()
    rows = [summarize(folder, args.near_threshold) for folder in args.runs]
    with args.output.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
