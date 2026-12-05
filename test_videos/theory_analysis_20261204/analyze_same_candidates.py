"""Evaluate the original Strategy C model and plot the fixed candidate scene."""
import csv
import math
from pathlib import Path
from types import SimpleNamespace

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np

from travel_time.continuous_timing import connect_start
from travel_time.continuous_timing_v3 import evaluate_path

root = Path(__file__).resolve().parent
cells = np.loadtxt(root / "same_candidate_grid.csv", delimiter=",", dtype=int)
res = float(np.float32(0.1))
grid = SimpleNamespace(
    width=cells.shape[1], height=cells.shape[0], resolution=res,
    origin_x=0., origin_y=0., origin_yaw=0., data=cells.ravel(), allow_unknown=False,
)
start = (4.05, 3.05)
goals = {"A": (6.05, 3.05), "B": (4.05, 5.25), "C": (1.45, 3.05)}
results = []
colors = {"A": "#b05510", "B": "#21639e", "C": "#257556"}
fig, ax = plt.subplots(figsize=(7.1, 5.3), constrained_layout=True)
ax.imshow(np.where(cells < 0, 0, np.where(cells == 0, 1, 2)),
          cmap=ListedColormap(["#aeb9c7", "#f4f5f5", "#2a3748"]), origin="lower",
          extent=[0, grid.width * res, 0, grid.height * res], interpolation="nearest")
for name, goal in goals.items():
    path, _ = connect_start([start, goal], start, grid, max_deviation_m=0.20)
    # Straight known-free centerlines supplied explicitly as model inputs.
    for frac in np.linspace(0, 1, 101):
        x, y = ((1 - frac) * s + frac * g for s, g in zip(start, goal))
        assert cells[math.floor(y / res), math.floor(x / res)] == 0
    timing = evaluate_path(path, 0., None, grid, 0., 0., goal_xy=goal)
    witness = timing["timing_witness_v3"]
    angle = sum(abs(segment.get("signed_turn_rad", 0.)) for segment in witness["geometry"])
    pivot = sum(segment["dt_s"] for segment in witness["pivots"])
    results.append([name, *goal, math.dist(start, goal), angle, pivot, timing["time_accel_v3_s"]])
    ax.plot(*zip(start, goal), color=colors[name], lw=2, ls="--")
    ax.scatter(*goal, color=colors[name], zorder=5)
    ax.annotate(f"{name}", goal, xytext=(6, 7), textcoords="offset points",
                color=colors[name], fontweight="bold")
observation = (1.732843, 2.767157)
ax.scatter(*observation, marker="D", s=45, color=colors["C"], zorder=6)
ax.annotate("Observation viewpoint", observation, xytext=(4, -18), textcoords="offset points",
            color=colors["C"], fontsize=9)
ax.arrow(*start, .55, 0., head_width=.14, head_length=.17, width=.02,
         length_includes_head=True, zorder=7, color="#222222")
ax.set(xlabel="Map x (m)", ylabel="Map y (m)",
       title="Same map and pose • three frontier representatives")
fig.savefig(root / "same_candidates.png", dpi=180)
with (root / "same_candidates_timing.csv").open("w", newline="") as out:
    writer = csv.writer(out)
    writer.writerow(["candidate", "x_m", "y_m", "length_m", "predicted_turn_rad", "pivot_s", "strategy_c_s"])
    writer.writerows(results)
print(f"Winner: {min(results, key=lambda row: row[-1])[0]}")
