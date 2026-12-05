#!/usr/bin/env python3
"""Create static figures from scoring fixtures and optional Gazebo SLAM snapshots."""
import argparse
import csv
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import BoundaryNorm, ListedColormap
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from travel_time.continuous_timing_v3 import evaluate_path

MAP_COLORS = ListedColormap(["#d2d7df", "#f5f6f8", "#248d68", "#2282ab", "#243042"])
MAP_LEVELS = BoundaryNorm([-1.5, -0.5, 0.5, 1.5, 2.5, 101], MAP_COLORS.N)


def draw_map(ax, cells, res):
    ax.imshow(cells, origin="lower", extent=(0, cells.shape[1] * res, 0, cells.shape[0] * res),
              cmap=MAP_COLORS, norm=MAP_LEVELS, interpolation="nearest")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")


def plot_safety(xml, out):
    values = {item.attrib["name"]: float(item.attrib["value"])
              for item in ET.parse(xml).iter("property")}
    cells = np.full((70, 65), 100)
    cells[12:65, 11:30] = 0
    cells[17:24, 20:56] = 0
    start = (2.05, 2.05)
    fig, ax = plt.subplots(figsize=(6.4, 6.6), constrained_layout=True)
    draw_map(ax, cells, .1)
    rows = []
    for label, prefix, goal, color in (("A  Narrow", "near", (4.65, 2.05), "#c76f27"),
                                        ("B  Wide", "far", (2.05, 5.15), "#147b56")):
        length = values[f"{prefix}_distance_m"]
        penalty = values[f"{prefix}_clearance_cost"]
        rows.append((label, length, penalty, length + penalty))
        ax.plot(*zip(start, goal), color=color, marker="o", lw=3)
    for (label, length, penalty, score), y in zip(rows, (.87, .79)):
        ax.text(.96, y, f"{label}   {length:.2f} + {penalty:.2f} = {score:.2f}",
                transform=ax.transAxes, ha="right", color="white", fontsize=10)
    ax.text(*start, " Start", ha="left", va="bottom", fontsize=9)
    ax.set_title("Safety selects B • lower summed cost\nC++ corridor fixture, w_distance=1, w_clearance=3, d_pref=0.80 m")
    fig.savefig(out / "01_safety.png", dpi=200)
    plt.close(fig)
    return rows


def visible_cells(cells, res, target):
    """Replay the C++ area-mode rays in local map coordinates."""
    x, y, yaw = target
    result = np.zeros(cells.shape, dtype=bool)
    for ray in range(72):
        a = yaw + math.tau / 72 * ray
        distance = res / 2
        while distance <= 2.5:
            col = math.floor((x + math.cos(a) * distance) / res)
            row = math.floor((y + math.sin(a) * distance) / res)
            if not (0 <= row < cells.shape[0] and 0 <= col < cells.shape[1]):
                break
            if cells[row, col] >= 50:
                break
            if cells[row, col] < 0:
                result[row, col] = True
            distance += res / 2
    return result


def plot_observation(expected_counts, out):
    res = float(np.float32(.05))
    cells = np.zeros((100, 160), dtype=np.int8)
    cells[:, 80:] = -1
    cells[:62, 79] = 100
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.1), constrained_layout=True)
    rows = []
    for ax, label, y, expected in zip(axes, ("A", "B"), (1.55, 3.50), expected_counts):
        target = (3.55, y, 0.0)
        mask = visible_cells(cells, res, target)
        count = np.count_nonzero(mask)
        if count != expected:
            raise ValueError(f"Candidate {label} mask gives {count} cells, C++ gives {expected}")
        highlighted = cells.copy()
        highlighted[mask] = 1
        draw_map(ax, highlighted, res)
        ax.scatter(*target[:2], c="#bf6713", s=50, zorder=5)
        ax.set_title(f"{label} • {count} predicted unknown cells ({count * res**2:.2f} m²)")
        rows.append((label, count, count * res**2))
    fig.suptitle("Information gain • candidate view through the opening\n2.5 m range, 360° view, 5° ray spacing")
    fig.savefig(out / "02_observation.png", dpi=200)
    plt.close(fig)
    return rows


def plot_timing(out):
    grid = SimpleNamespace(width=60, height=60, resolution=.10, data=[0] * 3600,
                           origin_x=0, origin_y=0, origin_yaw=0)
    start = (2.5, 2.0)
    heading = math.pi / 2
    fig, ax = plt.subplots(figsize=(6.8, 5), constrained_layout=True)
    ax.set_aspect("equal")
    ax.set(xlim=(1.9, 4.2), ylim=(1.4, 3.7), xlabel="x (m)", ylabel="y (m)")
    ax.grid(alpha=.22)
    ax.arrow(*start, 0, .5, width=.025, color="#202d40", length_includes_head=True, zorder=4)
    ax.text(2.43, 2.30, "Heading", ha="right")
    rows = []
    for label, goal, color, xytext in (("A", (3.5, 2.0), "#c76f27", (3.65, 2.10)),
                                       ("B", (2.5, 3.0), "#147b56", (2.62, 3.12))):
        timing = evaluate_path([start, goal], heading, None, grid)
        witness = timing["timing_witness_v3"]
        heading_change = abs(math.degrees(math.remainder(
            math.atan2(goal[1] - start[1], goal[0] - start[0]) - heading, math.tau
        )))
        cost = timing["time_accel_v3_s"]
        length = math.dist(start, goal)
        rows.append((label, length, heading_change, cost,
                     sum(part["dt_s"] for part in witness["pivots"])))
        ax.plot(*zip(start, goal), color=color, marker="o", lw=3)
        ax.annotate(f"{label}   {heading_change:.0f}°\n{cost:.2f} s", goal, xytext=xytext,
                    color=color, fontsize=11)
    ax.set_title("Travel time selects B • same 1 m length\nActual Strategy C model, initial speed 0")
    fig.savefig(out / "03_heading.png", dpi=200)
    plt.close(fig)
    return rows


def plot_snapshot(path, out):
    with np.load(path) as sample:
        old, new = sample["before"], sample["after"]
        ox, oy, res, yaw = sample["before_geometry"]
        nx, ny, nres, nyaw = sample["after_geometry"]
        x, y, target_yaw = sample["target"]
        duration = float(sample["elapsed_sim_s"])
    c, s = math.cos(yaw), math.sin(yaw)
    target = (c * (x - ox) + s * (y - oy), -s * (x - ox) + c * (y - oy), target_yaw - yaw)
    predicted = visible_cells(old, res, target)
    rows, cols = np.nonzero(old < 0)
    lx, ly = (cols + .5) * res, (rows + .5) * res
    wx, wy = ox + c * lx - s * ly, oy + s * lx + c * ly
    dx, dy = wx - nx, wy - ny
    c2, s2 = math.cos(nyaw), math.sin(nyaw)
    ix = np.floor((c2 * dx + s2 * dy) / nres).astype(int)
    iy = np.floor((-s2 * dx + c2 * dy) / nres).astype(int)
    in_new = (ix >= 0) & (iy >= 0) & (ix < new.shape[1]) & (iy < new.shape[0])
    nearby = np.hypot(lx - target[0], ly - target[1]) <= 2.5
    valid = in_new & nearby
    known = new[iy[valid], ix[valid]] >= 0
    observed = np.zeros(old.shape, dtype=bool)
    observed[rows[valid][known], cols[valid][known]] = True

    fig, axes = plt.subplots(1, 2, figsize=(10, 5), constrained_layout=True)
    base = np.where(old < 0, -1, np.where(old >= 50, 100, 0)).astype(np.int8)
    plot_names = ["Replayed rays", "Unknown → known in SLAM"]
    counts = [np.count_nonzero(predicted), np.count_nonzero(observed)]
    for ax, mask, color, label, count in zip(axes, (predicted, observed), (1, 2), plot_names, counts):
        view = base.copy()
        view[mask] = color
        draw_map(ax, view, res)
        ax.scatter(*target[:2], c="#bf6713", s=35)
        ax.set_xlim(target[0] - 2.7, target[0] + 2.7)
        ax.set_ylim(target[1] - 2.7, target[1] + 2.7)
        ax.set_title(f"{label}\n{count} cells · {count * res**2:.2f} m²")
    fig.suptitle(f"Gazebo observation goal • {duration:.1f} simulated seconds to near-goal map")
    fig.savefig(out / f"04_{path.stem}.png", dpi=180)
    plt.close(fig)
    return path.stem, duration, *counts, *(count * res**2 for count in counts), int(np.sum(predicted & observed))


def write_csv(path, header, rows):
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("safety_xml", type=Path)
    parser.add_argument("observation_cells", type=Path)
    parser.add_argument("--snapshots", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    write_csv(args.output / "safety.csv", ("candidate", "length_m", "penalty", "score"),
              plot_safety(args.safety_xml, args.output))
    write_csv(args.output / "observation.csv", ("candidate", "cells", "area_m2"),
              plot_observation([int(line) for line in args.observation_cells.read_text().splitlines()], args.output))
    write_csv(args.output / "travel_time.csv", ("candidate", "length_m", "turn_deg", "time_s", "pivot_s"),
              plot_timing(args.output))
    if args.snapshots:
        results = [plot_snapshot(path, args.output)
                   for path in sorted(args.snapshots.glob("observation_target_*.npz"))[:2]]
        if results:
            write_csv(args.output / "observed_vs_predicted.csv",
                      ("target", "elapsed_sim_s", "predicted_cells", "observed_cells",
                       "predicted_m2", "observed_m2", "overlap_cells"), results)


if __name__ == "__main__":
    main()
