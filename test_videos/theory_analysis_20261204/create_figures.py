"""Draw slides from the saved Gazebo coverage and odometry summaries."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt

root = Path(__file__).resolve().parent
old_root = root.parent / "presentation_20261203"
modes = {"safety": ("Safety", "#28689f"), "observation": ("Observation", "#26795b"),
         "travel_time": ("Travel Time C", "#b45116")}
with (old_root / "metrics.csv").open() as stream:
    rows = list(csv.DictReader(stream))

fig, axes = plt.subplots(1, 2, figsize=(11, 4.5), sharex=True, sharey=True, constrained_layout=True)
for panel, directory, title in zip(axes, (old_root, root), ("Prior 8-map batch", "New sequential rerun")):
    for mode, (label, color) in modes.items():
        folder = directory / "trials" / mode / "mixed_rooms"
        if not (folder / "exploration_start_ros").is_file():
            continue
        start = float((folder / "exploration_start_ros").read_text())
        with (folder / "coverage_series.csv").open() as stream:
            points = [(float(row["ros_seconds"]) - start, float(row["coverage"]) * 100)
                      for row in csv.DictReader(stream) if float(row["ros_seconds"]) >= start]
        if not points:
            continue
        t, coverage = zip(*points)
        panel.plot(t, coverage, label=label, color=color, lw=2)
        panel.scatter(t[-1], coverage[-1], color=color, s=18)
    panel.axhline(90, color="#68707a", ls="--", lw=1)
    panel.set_title(title)
    panel.set_ylim(0, 100)
    panel.legend(loc="lower right", frameon=False, fontsize=8)
    panel.grid(alpha=0.22)
fig.suptitle("mixed_rooms • coverage before the first 90% event or run limit")
fig.supxlabel("Simulated seconds since exploration start")
fig.supylabel("Reference free space mapped (%)")
fig.savefig(root / "mixed_rooms_coverage.png", dpi=200)
plt.close(fig)

fig, axes = plt.subplots(1, 2, figsize=(8.7, 3.6), constrained_layout=True)
selected = [row for row in rows if row["world"] == "turning_corridors" and row["mode"] in
            ("safety", "travel_time") and row["coverage_90_reached"] == "True"]
for ax, (field, label, unit) in zip(axes, (
        ("exploration_abs_turn_rad", "Accumulated absolute turn", "rad"),
        ("time_to_90_sim_s", "Time to 90% coverage", "sim s"))):
    bars = ax.bar([modes[r["mode"]][0] for r in selected], [float(r[field]) for r in selected],
                  color=[modes[r["mode"]][1] for r in selected], width=.54)
    ax.bar_label(bars, fmt="%.2f", padding=3)
    ax.set_title(label)
    ax.set_ylabel(unit)
    ax.set_ylim(0, max(b.get_height() for b in bars) * 1.20)
    ax.grid(axis="y", alpha=.18)
    ax.set_axisbelow(True)
fig.suptitle("turning_corridors • two runs that reached 90%")
fig.savefig(root / "turning_corridors_tradeoff.png", dpi=200)
