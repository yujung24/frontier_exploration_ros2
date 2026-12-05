#!/usr/bin/env bash
set -eo pipefail
repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/humble/setup.bash
source "${MODE1_INSTALL_PREFIX:-/tmp/mode1-release-install}/local_setup.bash"
export ROS_DOMAIN_ID=${MODE1_DOMAIN:-88} ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI="http://127.0.0.1:$((11300+ROS_DOMAIN_ID))"
export TURTLEBOT3_MODEL=burger GAZEBO_MODEL_PATH=/opt/ros/humble/share/turtlebot3_gazebo/models
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 LP_NUM_THREADS=1
export ALSOFT_DRIVERS=null
export RCUTILS_COLORIZED_OUTPUT=0
mode=${FRONTIER_VALIDATION_MODE:-safety}
case "$mode" in
    safety|observation|travel_time) ;;
    *) printf 'Invalid selection mode: %s\n' "$mode" >&2; exit 2 ;;
esac
outroot=${MODE1_OUTPUT:-$repo/test_videos/mode1_resume_20261202}
mkdir -p "$outroot"
outroot=$(cd "$outroot" && pwd)
validation_status=0
pids=()
cleanup() {
    for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
    sleep 3
    for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    wait || true
    pids=()
}
trap cleanup EXIT
trap 'exit 130' INT TERM
run() { local log=$1; shift; setsid "$@" >"$log" 2>&1 & pids+=("$!"); }
if (($# == 0)); then set -- map_2 map_4; fi
for world in "$@"; do
    test -f "$repo/worlds/$world.world" || exit 2
    out="$outroot/$world"
    if test -d "$out"; then out="$outroot/${world}_$(date +%s)"; fi
    mkdir -p "$out"
    cd "$out"
    export ROS_LOG_DIR="$out/roslogs"
    export FRONTIER_VIDEO_LABEL="$world | $mode"
    gazebo_world="$repo/worlds/$world.world"
    if [[ ${FRONTIER_GAZEBO_CAMERA:-0} == 1 ]]; then
        /usr/bin/python3 "$repo/scripts/validation/add_world_camera.py" \
            "$gazebo_world" "$repo/maps/ground_truth/$world.yaml" "$out/recording.world"
        gazebo_world="$out/recording.world"
    fi
    run gazebo.log ros2 launch "$repo/launch/custom_world.launch.py" "world:=$gazebo_world" gui:=false use_sim_time:=true
    run slam.log ros2 launch "$repo/launch/burger_slam.launch.py" use_sim_time:=true
    run nav.log ros2 launch "$repo/launch/burger_navigation.launch.py" use_sim_time:=true
    run coverage.log /usr/bin/python3 "$repo/scripts/coverage_monitor.py" --series-output coverage_series.csv --reference-map "$repo/maps/ground_truth/$world.yaml" --target-coverage 0.90 --no-auto-stop --output coverage.json --ros-args -p use_sim_time:=true
    extra_explorer_args=()
    if [[ -n ${FRONTIER_VALIDATION_PARAMS:-} ]]; then
        extra_explorer_args+=("params_file:=$FRONTIER_VALIDATION_PARAMS")
    fi
    if [[ -n ${FRONTIER_SAFETY_CLEARANCE_WEIGHT:-} ]]; then
        extra_explorer_args+=("safety_clearance_weight:=$FRONTIER_SAFETY_CLEARANCE_WEIGHT")
    fi
    if [[ -n ${FRONTIER_SAFETY_PREFERRED_CLEARANCE:-} ]]; then
        extra_explorer_args+=("safety_preferred_clearance_m:=$FRONTIER_SAFETY_PREFERRED_CLEARANCE")
    fi
    if [[ ${FRONTIER_RECORD_CLEARANCE:-0} == 1 ]]; then
        run clearance.log /usr/bin/python3 "$repo/scripts/validation/record_clearance.py" "$repo/maps/ground_truth/$world.yaml" --ros-args -p use_sim_time:=true
    fi
    run video.log /usr/bin/python3 "$repo/scripts/validation/record_2d.py" --ros-args -p use_sim_time:=true
    recorder=${pids[-1]}
    ready=false
    for _ in $(seq 1 100); do
        if test -f video_ready &&
            { [[ ${FRONTIER_GAZEBO_CAMERA:-0} != 1 ]] || test -f gazebo_exploration_and_global.mp4; }; then
            ready=true
            break
        fi
        sleep 1
    done
    if [[ "$ready" != true ]]; then
        printf 'SLAM or Gazebo camera readiness timeout\n' | tee finished >&2
        cleanup
        validation_status=1
        continue
    fi
    if [[ -n ${FRONTIER_PHYSICS_UPDATE_RATE:-} ]]; then
        if [[ ${FRONTIER_GAZEBO_CAMERA:-0} == 1 && ${FRONTIER_PHYSICS_USE_COMMAND:-0} != 1 ]]; then
            printf 'World SDF real_time_update_rate=%s\n' "$FRONTIER_PHYSICS_UPDATE_RATE" > physics.log
        elif ! timeout --kill-after=2 10 gz physics -u "$FRONTIER_PHYSICS_UPDATE_RATE" > physics.log 2>&1; then
            printf 'Gazebo physics update-rate command failed\n' | tee finished >&2
            cleanup
            validation_status=1
            continue
        fi
        timeout --kill-after=2 6 gz stats -p -d 3 >> physics.log 2>&1 || true
    fi
    sleep 5
    if [[ $mode == observation && ${FRONTIER_CAPTURE_OBSERVATION:-0} == 1 ]]; then
        run observation_examples.log /usr/bin/python3 "$repo/scripts/validation/record_observation.py" \
            --ros-args -p use_sim_time:=true
        extra_explorer_args+=("log_level:=debug")
    fi
    touch exploration_started
    run explore.log ros2 launch "$repo/launch/frontier_explorer.launch.py" use_sim_time:=true "selection_mode:=$mode" rviz_enabled:=false mission_manager_enabled:=true "world_name:=$world" "mission_config:=$repo/config/mission.yaml" mission_output:=mission.json planner_id:=GridBased "${extra_explorer_args[@]}"
    deadline=$((SECONDS+${MODE1_DEADLINE:-1200}))
    status='Wall-time limit reached'
    while ((SECONDS<deadline)); do
        if test -s coverage.json && rg -q frontier_exhausted coverage.json; then status="Frontiers exhausted below target"; break; fi
        if test -s mission.json; then status='Mission result recorded'; break; fi
        if [[ -n ${FRONTIER_SIM_DEADLINE:-} ]] && ! test -s coverage.json &&
            test -s sim_seconds && test -s exploration_start_ros &&
            awk -v start="$(cat exploration_start_ros)" -v now="$(cat sim_seconds)" \
                -v limit="$FRONTIER_SIM_DEADLINE" 'BEGIN {exit !(now-start>=limit)}'; then
            status='Exploration sim-time limit reached'
            break
        fi
        sleep 2
    done
    printf '%s\n' "$status" > finished
    for _ in $(seq 1 15); do kill -0 "$recorder" 2>/dev/null || break; sleep 1; done
    printf '%s: %s (%s)\n' "$world" "$status" "$out"
    cleanup
    python3 "$repo/scripts/validation/validate_results.py" "$out" || validation_status=1
done
exit "$validation_status"
