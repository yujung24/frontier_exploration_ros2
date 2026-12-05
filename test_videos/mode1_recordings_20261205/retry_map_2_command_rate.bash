#!/usr/bin/env bash
set -uo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd "$root/../.." && pwd)
cd "$repo"
until test -f "$root/sequential_completed"; do sleep 12; done
export MODE1_INSTALL_PREFIX=/tmp/frontier-theory-install MODE1_DEADLINE=660 MODE1_DOMAIN=108
export FRONTIER_RECORD_CLEARANCE=1 FRONTIER_GAZEBO_CAMERA=1
export FRONTIER_PHYSICS_UPDATE_RATE=2000 FRONTIER_PHYSICS_USE_COMMAND=1 FRONTIER_SIM_DEADLINE=720
export FRONTIER_VALIDATION_MODE=safety FRONTIER_VALIDATION_PARAMS="$root/shared.yaml"
export MODE1_OUTPUT="$root/trials/safety" FRONTIER_SLAM_LOOP_CLOSING=true
bash scripts/run_mode1_validation.bash map_2
