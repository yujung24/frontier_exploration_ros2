#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd "$root/../.." && pwd)
cd "$repo"
source /opt/ros/humble/setup.bash
export ROS_LOG_DIR=/tmp/frontier-theory-ros
MAKEFLAGS=-j2 colcon --log-base /tmp/frontier-theory-colcon build --base-paths . --build-base /tmp/frontier-theory-build --install-base /tmp/frontier-theory-install --packages-select frontier_exploration_ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source /tmp/frontier-theory-install/local_setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=114 ctest --test-dir /tmp/frontier-theory-build/frontier_exploration_ros2 --output-on-failure | tee "$root/ctest.log"
for mode in safety observation travel_time; do
    if [[ -s "$root/trials/$mode/mixed_rooms/finished" ]]; then continue; fi
    MODE1_INSTALL_PREFIX=/tmp/frontier-theory-install MODE1_DOMAIN=110 MODE1_DEADLINE=480 MODE1_OUTPUT="$root/trials/$mode" FRONTIER_VALIDATION_MODE="$mode" FRONTIER_VALIDATION_PARAMS="$root/shared.yaml" FRONTIER_SLAM_LOOP_CLOSING=false FRONTIER_RECORD_CLEARANCE=1 FRONTIER_GAZEBO_CAMERA=1 FRONTIER_PHYSICS_UPDATE_RATE=2000 FRONTIER_SIM_DEADLINE=480 scripts/run_mode1_validation.bash mixed_rooms || true
done
date -Is > "$root/completed"
