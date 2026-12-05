#!/usr/bin/env bash
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd "$root/../.." && pwd)
cd "$repo"
export MODE1_INSTALL_PREFIX=/tmp/frontier-theory-install MODE1_DEADLINE=900
export FRONTIER_RECORD_CLEARANCE=1 FRONTIER_GAZEBO_CAMERA=1
export FRONTIER_PHYSICS_UPDATE_RATE=2000 FRONTIER_SIM_DEADLINE=720
export FRONTIER_VALIDATION_MODE=safety FRONTIER_VALIDATION_PARAMS="$root/shared.yaml"
export MODE1_OUTPUT="$root/trials/safety"
worker() {
    export MODE1_DOMAIN=$1
    shift
    for world in "$@"; do
        if test -f "$MODE1_OUTPUT/$world/finished"; then continue; fi
        case $world in map_1|map_2) export FRONTIER_SLAM_LOOP_CLOSING=true ;; *) export FRONTIER_SLAM_LOOP_CLOSING=false ;; esac
        printf '%s Starting %s loop_closing=%s\n' "$(date -Is)" "$world" "$FRONTIER_SLAM_LOOP_CLOSING"
        bash scripts/run_mode1_validation.bash "$world" || true
    done
}
worker 105 map_2 mixed_rooms map_3 turning_corridors >"$root/worker_0.log" 2>&1 &
first=$!
sleep 9
worker 106 map_1 different_room_sizes two_passages map_4 >"$root/worker_1.log" 2>&1 &
second=$!
wait "$first" "$second"
date -Is >"$root/initial_completed"
