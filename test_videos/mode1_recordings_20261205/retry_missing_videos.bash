#!/usr/bin/env bash
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd "$root/../.." && pwd)
cd "$repo"
export MODE1_INSTALL_PREFIX=/tmp/frontier-theory-install MODE1_DEADLINE=660 MODE1_DOMAIN=107
export FRONTIER_RECORD_CLEARANCE=1 FRONTIER_GAZEBO_CAMERA=1
export FRONTIER_PHYSICS_UPDATE_RATE=2000 FRONTIER_SIM_DEADLINE=720
export FRONTIER_VALIDATION_MODE=safety FRONTIER_VALIDATION_PARAMS="$root/shared.yaml"
export MODE1_OUTPUT="$root/trials/safety"
if [[ ${1:-} == --after-initial ]]; then
    shift
    until test -f "$root/initial_completed"; do sleep 15; done
fi
if (( $# == 0 )); then
    set -- map_1 different_room_sizes two_passages map_4 map_2 mixed_rooms map_3 turning_corridors
fi
has_video() {
    for dir in "$MODE1_OUTPUT/$1" "$MODE1_OUTPUT/${1}_"*; do
        if [[ -s "$dir/finished" && -s "$dir/gazebo_exploration_and_global.mp4" &&
              -s "$dir/global_planning_and_navigation.mp4" ]] &&
            rg -q '"state": "MISSION_COMPLETE"' "$dir/mission.json" 2>/dev/null; then
            return 0
        fi
    done
    return 1
}
for world in "$@"; do
    if has_video "$world"; then continue; fi
    case $world in map_1|map_2) export FRONTIER_SLAM_LOOP_CLOSING=true ;; *) export FRONTIER_SLAM_LOOP_CLOSING=false ;; esac
    printf '%s Starting %s direct retry, loop_closing=%s\n' "$(date -Is)" "$world" "$FRONTIER_SLAM_LOOP_CLOSING"
    bash scripts/run_mode1_validation.bash "$world" || true
done
date -Is >"$root/sequential_completed"
