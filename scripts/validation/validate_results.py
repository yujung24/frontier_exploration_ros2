#!/usr/bin/env python3
import json
import math
import subprocess
import sys
from pathlib import Path
failed=False
for arg in sys.argv[1:]:
    folder=Path(arg)
    try:
        mission=json.loads((folder/'mission.json').read_text())
        coverage=json.loads((folder/'coverage.json').read_text())
        assert coverage['coverage']>=.90, 'coverage below 90%'
        assert mission['state']=='MISSION_COMPLETE', mission.get('error', mission['state'])
        nav=mission['navigation']; plan=nav['global_plan']
        assert nav['return']['success'] and nav['final']['success'], 'navigation failure'
        assert plan['success'] and plan['pose_count']>1 and plan['path_length_m']>0, 'invalid plan'
        points=json.loads((folder/'global_path_xy.json').read_text())
        assert points==plan['path_xy'], 'recorded path differs from action result'
        for point,key in [(points[0],'start'),(points[-1],'goal')]:
            position=plan[key]['position']
            assert math.dist(point,[position['x'],position['y']])<=.5, 'endpoint mismatch'
        for name in ('exploration_and_global.mp4','global_planning_and_navigation.mp4'):
            subprocess.run(['ffmpeg','-nostdin','-v','error','-i',str(folder/name),
                            '-f','null','-'],check=True,stdout=subprocess.DEVNULL)
        print(f"PASS {folder.name}: {coverage['coverage']:.2%}, {plan['path_length_m']:.3f} m")
    except Exception as error:
        failed=True
        print(f"FAIL {folder}: {error}",file=sys.stderr)
if not sys.argv[1:]:
    print('Usage: validate_results.py RUN_DIRECTORY [RUN_DIRECTORY ...]',file=sys.stderr)
    failed=True
sys.exit(int(failed))
