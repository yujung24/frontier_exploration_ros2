#!/usr/bin/env python3
"""Extract the final-global-path segment from the legacy 960x720 recordings."""
import json
import subprocess
from pathlib import Path
import cv2
import numpy as np

root=Path(__file__).resolve().parents[2]
source=root/'test_videos/mode1_fixed_corners'
dest=root/'test_videos/global_planning'
dest.mkdir(exist_ok=True)
results={}
for name in ['different_room_sizes','map_1','map_3','mixed_rooms','turning_corridors','two_passages']:
    path=source/f'{name}.mp4'
    cap=cv2.VideoCapture(str(path))
    fps=cap.get(cv2.CAP_PROP_FPS)
    first=None
    index=0
    while True:
        ok,frame=cap.read()
        if not ok:break
        b,g,r=frame[100:645].transpose(2,0,1)
        if np.count_nonzero((r>155)&(g<110)&(b>90)&(b<190))>=20:
            first=index/fps
            break
        index+=1
    cap.release()
    if first is None:raise RuntimeError(f'No final global path found: {path}')
    start=max(0,first-.5)
    out=dest/f'{name}_global_planning.mp4'
    subprocess.run(['ffmpeg','-nostdin','-v','error','-y','-ss',str(start),'-i',str(path),
        '-vf','tpad=stop_mode=clone:stop_duration=4','-c:v','libx264','-crf','22','-preset','fast',
        '-threads','1',str(out)],check=True)
    results[name]={'source':str(path.relative_to(root)), 'clip_start_s':start,
                   'first_global_path_s':first,'output':out.name}
    print(name,round(first,2),out)
(dest/'legacy_clip_sources.json').write_text(json.dumps(results,indent=2))
(dest/'README.md').write_text(
    '# Global planning video clips\n\n'
    'These six clips are extracted from the successful 2026-12-01 recordings. '
    'They begin immediately before the pink mission global path appears and retain the original playback speed; '
    'the final frame is held for four seconds. This shows the returned path and subsequent navigation, '
    'not an animation of the planner internal search. Source video timestamps are in legacy_clip_sources.json.\n'
    'New runs record global_planning_and_navigation.mp4 directly from /mission/global_path.\n')
