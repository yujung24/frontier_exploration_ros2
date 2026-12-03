# Frontier Exploration ROS 2

This project is based on [mertgulerx/frontier_exploration_ros2](https://github.com/mertgulerx/frontier_exploration_ros2) and extends it with three frontier selection methods for autonomous exploration and performance evaluation using ROS 2, Gazebo, SLAM Toolbox, and Nav2.

## 1. Launch the Simulation

Run each command in a separate terminal.

### Terminal 1: Gazebo

```bash
ros2 launch frontier_exploration_ros2 custom_world.launch.py \
  world:=mixed_rooms.world \
  use_sim_time:=true \
  x_pose:=0.0 y_pose:=0.0
```

### Terminal 2: SLAM Toolbox

```bash
ros2 launch frontier_exploration_ros2 burger_slam.launch.py use_sim_time:=true
```

### Terminal 3: Nav2

```bash
cd ~/colcon_ws/src/frontier_exploration_ros2
ros2 launch ./launch/burger_navigation.launch.py use_sim_time:=true
```

The Burger launch uses Nav2 Regulated Pure Pursuit to turn toward the path
before following it through corners. Its `GridBased` planner uses Smac 2D
to plan through known space.

## 2. Frontier Selection Methods

Choose one of the following three methods.
Run only one frontier explorer at a time.

### Method 1: Safety-Based Selection

Selects frontiers based on path cost and obstacle clearance.
Safety rejects blocked targets and paths below the robot's minimum clearance.
If the representative target fails these checks, Safety scores nearby known-free
approach points and retries frontier extraction on the raw SLAM map if the
processed map yields no reachable candidate. With the stock parameters, the
Safety launch cancels a frontier after 60 seconds without meaningful progress
and suppresses the region for 90 seconds. When all candidates are suppressed,
the robot returns to the exploration start while waiting for a new candidate. Custom parameter files can configure the watchdog and
suppression behavior. Low observation gain alone does not cancel an active Safety goal.

```bash
ros2 launch frontier_exploration_ros2 frontier_explorer.launch.py \
  use_sim_time:=true \
  selection_mode:=safety \
  safety_preferred_clearance_m:=0.80 \
  safety_clearance_weight:=3.0 \
  frontier_suppression_enabled:=true \
  frontier_suppression_attempt_threshold:=2 \
  frontier_suppression_timeout_s:=30.0 \
  frontier_visit_tolerance:=0.80
```

### Method 2: Observation-Based Selection

Evaluates free viewpoints around each frontier. Virtual LiDAR rays use the
configured range, field of view, and angular step. Rays stop at known walls.
The scorer counts each sampled unknown cell once to estimate observable area.
It rewards that area relative to sensor range and penalizes approach distance
and nearby costmap obstacles. The selected viewpoint becomes the Nav2 goal.
If no eligible viewpoint remains, the explorer tries the MRTSP order.

```bash
ros2 launch frontier_exploration_ros2 frontier_explorer.launch.py \
  use_sim_time:=true \
  selection_mode:=observation
```

### Method 3: Travel-Time-Based Selection

Strategy C ranks Nav2 paths by estimated travel time using the current robot
heading and odometry. The model includes straight sections, curvature-limited
turns, and in-place rotations with linear and angular acceleration limits.
The exploration goal uses the last path segment's heading to avoid an
arbitrary final rotation. The separate mission still uses its configured goal
pose and the same Nav2 controller for all methods.

```bash
ros2 launch frontier_exploration_ros2 frontier_explorer.launch.py \
  use_sim_time:=true \
  selection_mode:=travel_time \
  time_strategy:=C \
  planner_id:=GridBased
```

## 3. Exploration Performance Evaluation

Run the coverage monitor in a separate terminal, preferably before starting frontier exploration, to evaluate exploration coverage against the ground-truth occupancy map.

The Burger worlds and reference maps use the same basename. Start Gazebo at
`x_pose:=0.0 y_pose:=0.0` to align the reference map with the exploration run.

| Gazebo world | Ground-truth YAML |
| --- | --- |
| `worlds/mixed_rooms.world` | `maps/ground_truth/mixed_rooms.yaml` |
| `worlds/two_passages.world` | `maps/ground_truth/two_passages.yaml` |
| `worlds/different_room_sizes.world` | `maps/ground_truth/different_room_sizes.yaml` |
| `worlds/turning_corridors.world` | `maps/ground_truth/turning_corridors.yaml` |

```bash
cd ~/colcon_ws/src/frontier_exploration_ros2

ros2 run frontier_exploration_ros2 coverage_monitor.py \
  --reference-map "$(pwd)/maps/ground_truth/mixed_rooms.yaml" \
  --target-coverage 0.90 \
  --output mixed_rooms_coverage.json
```

- **Reference map:** `maps/ground_truth/mixed_rooms.yaml`
- **Target coverage:** 90%
- **Output file:** `mixed_rooms_coverage.json`

For a fair comparison, use the same world, initial robot pose, and target coverage for all three methods.

Use a different output filename for each method to keep the evaluation results separate.

## 4. Optional Return-and-Final-Goal Mission

At 90% coverage, the Mission Manager asks Nav2 whether the configured route from the mission start to the final goal is available. It keeps frontier exploration active while that route is unavailable. After returning to the mission start, it computes the global path from the robot's actual pose and retries a failed plan up to two times. Once planning succeeds, it sends the configured final goal. Nav2 may replan during navigation.

Set the route in `config/mission.yaml` or pass another file with `mission_config:=...`. Coordinates use the `map` frame and yaw is in radians. Omit `start` to use the captured exploration start. Existing entries with `position` and `orientation` still specify a final goal.

```yaml
worlds:
  mixed_rooms:
    start: {x: 0.15, y: 0.0, yaw: 0.0}
    goal: {x: 1.5, y: -0.2, yaw: 0.0}
```

Launch the selected frontier method with:

```bash
ros2 launch frontier_exploration_ros2 frontier_explorer.launch.py \
  use_sim_time:=true \
  selection_mode:=safety \
  mission_manager_enabled:=true \
  world_name:=mixed_rooms \
  planner_id:=GridBased \
  mission_output:=mixed_rooms_mission.json
```

Run the coverage monitor without its standalone stop request so only the Mission Manager controls the transition:

```bash
ros2 run frontier_exploration_ros2 coverage_monitor.py \
  --reference-map "$(pwd)/maps/ground_truth/mixed_rooms.yaml" \
  --target-coverage 0.90 \
  --no-auto-stop \
  --output mixed_rooms_coverage.json
```

The coverage monitor publishes `coverage_target_reached`. The RViz configuration shows the planned path on `/mission/global_path` and the sampled robot trajectory on `/mission/actual_path`. The mission result stores the planning time, path length, and return and final navigation results.

## Reference

- [Original Frontier Exploration ROS 2 Repository](https://github.com/mertgulerx/frontier_exploration_ros2)
