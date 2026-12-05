"""Check that completed mission videos contain decodable frames."""
import csv
import json
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parent
rows = []
for folder in sorted((root / "trials" / "safety").iterdir()):
    result = folder / "mission.json"
    if not (folder / "finished").exists() or not result.is_file():
        continue
    if json.loads(result.read_text())["state"] != "MISSION_COMPLETE":
        continue
    for name in ("gazebo_exploration_and_global.mp4", "gazebo_final_navigation.mp4",
                 "global_planning_and_navigation.mp4", "exploration_and_global.mp4"):
        path = folder / name
        probe = subprocess.run([
            "ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
            "stream=width,height,duration,nb_frames", "-of", "json", str(path)
        ], check=True, text=True, capture_output=True)
        stream = json.loads(probe.stdout)["streams"][0]
        frames = int(stream["nb_frames"])
        duration = float(stream["duration"])
        assert frames > 1
        for when in (0., max(0., duration - 0.5)):
            decoded = subprocess.run([
                "ffmpeg", "-nostdin", "-threads", "1", "-v", "error", "-ss", str(when), "-i", str(path),
                "-frames:v", "1", "-f", "image2pipe", "-c:v", "png", "-threads", "1", "-"
            ], check=True, capture_output=True)
            assert decoded.stdout.startswith(b"\x89PNG")
        rows.append({
            "file": str(path.relative_to(root)), "frames": frames, "playback_duration_s": duration,
            "width": stream["width"], "height": stream["height"], "first_and_last_region_decoded": True,
        })
if not rows:
    raise SystemExit("No successful video runs")
with (root / "videos_verified.csv").open("w", newline="") as stream:
    writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
print(f"{len(rows)} videos with first and near-last frame decoded")
