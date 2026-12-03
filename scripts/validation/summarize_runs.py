#!/usr/bin/env python3
"""Summarize finished validation runs, including trials that miss the target."""
import argparse
import csv
import json
from pathlib import Path


def read_json(path):
    return json.loads(path.read_text()) if path.is_file() else {}


def summarize(folder):
    coverage = read_json(folder / "coverage.json")
    mission = read_json(folder / "mission.json")
    series_path = folder / "coverage_series.csv"
    series = []
    if series_path.is_file():
        with series_path.open(newline="") as stream:
            series = [row for row in csv.DictReader(stream) if row.get("coverage")]

    final = coverage.get("coverage")
    if final is None and series:
        final = float(series[-1]["coverage"])
    peak = max((float(row["coverage"]) for row in series), default=final)
    reached = coverage.get("reason") == "target_reached"
    finished = (folder / "finished").read_text().strip()
    navigation = mission.get("navigation", {})
    exploration = mission.get("exploration", {})
    area = coverage.get("net_observed_free_area_m2")
    seconds = coverage.get("elapsed_since_first_map_sim_s")
    distance = exploration.get("exploration_mission_distance_m")
    return {
        "run": folder.name,
        "final_coverage_pct": round(100 * final, 4) if final is not None else "",
        "peak_coverage_pct": round(100 * peak, 4) if peak is not None else "",
        "target_reached": reached,
        "coverage_reason": coverage.get("reason", ""),
        "run_exit": finished,
        "mission_state": mission.get("state", ""),
        "mission_error": mission.get("error", ""),
        "target_sim_s_since_first_map": (
            series[-1]["elapsed_since_first_map_s"] if reached and series else ""
        ),
        "exploration_distance_m": mission.get("exploration", {}).get(
            "exploration_mission_distance_m", ""
        ),
        "net_observed_free_area_m2": area,
        "observed_free_area_per_sim_s_m2": area / seconds if area is not None and seconds else None,
        "observed_free_area_per_meter_m2": area / distance if area is not None and distance else None,
        "exploration_turn_rad": exploration.get("cumulative_turn_rad"),
        "exploration_turning_sim_s": exploration.get("turning_time_sim_s"),
        "exploration_pivot_sim_s": exploration.get("pivot_time_sim_s"),
        "final_navigation_sim_s": navigation.get("final", {}).get("elapsed_sim_s"),
        "final_navigation_turn_rad": navigation.get("final", {}).get("cumulative_turn_rad"),
        "global_path_m": navigation.get("global_plan", {}).get("path_length_m", ""),
        "final_navigation": navigation.get("final", {}).get("success", ""),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path)
    args = parser.parse_args()
    rows = [
        summarize(folder)
        for folder in sorted(args.batch.iterdir())
        if folder.is_dir() and (folder / "finished").is_file()
    ]
    if not rows:
        parser.error("No finished runs")
    with (args.batch / "results.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
