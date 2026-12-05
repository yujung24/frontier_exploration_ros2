#!/usr/bin/env python3
"""Summarize each Safety attempt and draw the odometry/clearance evidence."""
from collections import Counter
import csv
import json
import math
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
import numpy as np
import yaml

root = Path(__file__).resolve().parent
repo = root.parents[1]
sys.path.insert(0, str(repo / "scripts"))
sys.path.insert(0, str(repo / "scripts" / "validation"))
from coverage_monitor import parse_pgm
from summarize_presentation import summarize, csv_rows


def motion_and_trace(folder, run):
    marker = folder / "exploration_start_ros"
    elapsed = run.get("observed_exploration_sim_s")
    if not marker.exists() or not elapsed:
        return {}, None
    start_time = float(marker.read_text())
    samples = np.array([
        [float(row[name]) for name in ("sim_s", "odom_x_m", "odom_y_m", "clearance_m", "yaw_rad")]
        for row in csv_rows(folder / "clearance_trace.csv")
        if row.get("yaw_rad") and start_time <= float(row["sim_s"]) <= start_time + elapsed
    ])
    if len(samples) < 2:
        return {}, None
    dt = np.diff(samples[:, 0])
    steps = np.linalg.norm(np.diff(samples[:, 1:3], axis=0), axis=1)
    turns = np.abs((np.diff(samples[:, 4]) + math.pi) % math.tau - math.pi)
    valid = (dt > 0.) & (dt <= .25) & (steps <= .60 * dt)
    moving = valid & (steps >= .02 * dt)
    turning = valid & (turns >= .10 * dt)
    near = moving & (samples[:-1, 3] < .15)

    def mean(amount, mask):
        duration = dt[mask].sum()
        return float(amount[mask].sum() / duration) if duration else None

    values = {
        "trace_valid_sim_s": float(dt[valid].sum()),
        "mean_linear_m_s": mean(steps, valid),
        "mean_abs_yaw_rate_rad_s": mean(turns, valid),
        "mean_moving_linear_m_s": mean(steps, moving),
        "mean_turning_abs_yaw_rate_rad_s": mean(turns, turning),
        "near_moving_distance_m": float(steps[near].sum()),
        "near_moving_time_sim_s": float(dt[near].sum()),
        "physical_contacts": "unmeasured",
    }
    return values, (samples, valid, near)


def plot_trace(reference, trace, output):
    samples, valid, near = trace
    meta = yaml.safe_load(reference.read_text())
    resolution = meta["resolution"]
    x, y, yaw = meta["origin"]
    if yaw:
        raise ValueError("Axis-aligned reference required")
    image = parse_pgm(reference.parent / meta["image"])[::-1]
    roads = ((255 - image) / 255 >= meta["occupied_thresh"]).astype(int)
    extent = (x, x + image.shape[1] * resolution, y, y + image.shape[0] * resolution)
    fig, ax = plt.subplots(figsize=(7, 5.4), constrained_layout=True)
    ax.imshow(roads, origin="lower", extent=extent, cmap="gray_r", vmin=0, vmax=1)
    points = samples[:, 1:3]
    segments = np.stack([points[:-1], points[1:]], axis=1)
    ax.add_collection(LineCollection(segments[valid & ~near], colors="#2d71ba", linewidths=1.0))
    ax.add_collection(LineCollection(segments[near], colors="#c63926", linewidths=1.8))
    ax.scatter(*points[0], color="#188663", s=45, zorder=7)
    ax.scatter(*points[-1], color="#8185ca", s=40, marker="s", zorder=7)
    lo, hi = points.min(axis=0) - 1.2, points.max(axis=0) + 1.2
    ax.set(xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), xlabel="Odom x (m)", ylabel="Odom y (m)",
           title=f"{reference.stem} | Safety exploration trace")
    ax.legend(handles=[
        Line2D([0], [0], color="#2d71ba", label="Valid odometry"),
        Line2D([0], [0], color="#c63926", label="Moving, estimated clearance < 0.15 m"),
        Line2D([0], [0], color="#188663", marker="o", linestyle="None", label="Start"),
        Line2D([0], [0], color="#8185ca", marker="s", linestyle="None", label="End of evaluation"),
    ], loc="upper right", fontsize=8)
    fig.savefig(output, dpi=165)
    plt.close(fig)


def main():
    rows = []
    candidates = sorted(folder for folder in (root / "trials" / "safety").iterdir()
                        if (folder / "finished").exists())
    for folder in candidates:
        world = next(path.stem for path in (repo / "worlds").glob("*.world")
                     if folder.name == path.stem or folder.name.startswith(f"{path.stem}_"))
        reference = repo / "maps" / "ground_truth" / f"{world}.yaml"
        resolution = yaml.safe_load(reference.read_text())["resolution"]
        run, _ = summarize(folder, world, resolution)
        started = (folder / "exploration_start_ros").exists()
        run["exploration_started"] = started
        if not started:
            for key in ("observed_exploration_sim_s", "net_observed_area_m2", "area_per_sim_s_m2",
                        "area_per_meter_m2", "exploration_distance_m", "exploration_abs_turn_rad",
                        "pivot_time_sim_s", "near_time_pct", "near_distance_pct",
                        "min_clearance_m", "mean_clearance_m"):
                run[key] = None
        values, trace = motion_and_trace(folder, run)
        setting = folder / "run_condition.json"
        run["loop_closure"] = json.loads(setting.read_text())["loop_closure"] if setting.exists() else world in ("map_1", "map_2")
        start = folder / "exploration_start_ros"
        last = folder / "sim_seconds"
        if start.is_file() and last.is_file():
            wall = (last.stat().st_mtime_ns - start.stat().st_mtime_ns) / 1e9
            sim = float(last.read_text()) - float(start.read_text())
            run["session_rtf_from_markers"] = sim / wall if wall > 0 and sim >= 0 else None
        rows.append({**run, **values})
        if trace is not None:
            plot_trace(reference, trace, folder / "exploration_clearance.png")
    if not rows:
        raise SystemExit("No completed attempts")
    columns = list(dict.fromkeys(key for row in rows for key in row))
    with (root / "metrics.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)
    print(Counter(row["mission_state"] or row["status"] for row in rows))


if __name__ == "__main__":
    main()
