#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <utility>

#include "frontier_exploration_ros2/frontier_explorer_core.hpp"
#include "frontier_exploration_ros2/safety_selection.hpp"

using namespace frontier_exploration_ros2;

int main(int argc, char **argv)
{
  if (argc != 2) {return 1;}
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.width = 80;
  grid.info.height = 65;
  grid.info.resolution = 0.10f;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(grid.info.width * grid.info.height, 100);
  const auto paint = [&](int x0, int x1, int y0, int y1, int value) {
    for (int y = y0; y < y1; ++y) {
      for (int x = x0; x < x1; ++x) {
        grid.data[y * grid.info.width + x] = value;
      }
    }
  };
  paint(13, 48, 7, 40, 0);
  paint(47, 63, 28, 34, 0);
  paint(34, 48, 39, 54, 0);
  paint(63, 67, 28, 34, -1);
  paint(36, 46, 54, 59, -1);
  paint(1, 13, 7, 49, -1);

  std::ofstream csv(argv[1]);
  for (std::size_t i = 0; i < grid.data.size(); ++i) {
    csv << static_cast<int>(grid.data[i]) << ((i + 1) % grid.info.width ? ',' : '\n');
  }
  const OccupancyGrid2d map(grid);
  geometry_msgs::msg::Pose start;
  start.position.x = 4.05;
  start.position.y = 3.05;
  start.orientation.w = 1.0;
  const std::array<std::pair<double, double>, 3> goals{{{6.05, 3.05}, {4.05, 5.25}, {1.45, 3.05}}};
  FrontierSequence candidates;
  FrontierExplorerCoreParams params;
  params.occ_threshold = 99;
  params.safety_robot_radius_m = 0.10;
  params.safety_preferred_clearance_m = 0.50;
  params.safety_distance_weight = 1.0;
  params.safety_clearance_weight = 2.0;
  params.frontier_selection_min_distance = 0.35;
  params.observation_sensor_range_m = 2.5;
  params.observation_lidar_fov_deg = 360.;
  params.observation_lidar_ray_step_deg = 5.;
  params.observation_viewpoint_count = 8.;
  params.observation_viewpoint_radius_m = 0.4;
  params.observation_distance_weight = 1.;
  params.observation_gain_weight = 2.;
  params.observation_obstacle_weight = 1.5;
  FrontierExplorerCoreCallbacks callbacks;
  callbacks.now_ns = []() {return 10'000'000'000LL;};
  callbacks.log_debug = [](const std::string &message) {std::cout << message << '\n';};
  callbacks.log_info = callbacks.log_warn = callbacks.log_error = [](const std::string &) {};
  FrontierExplorerCore core(params, callbacks);
  core.map = core.costmap = core.local_costmap = map;
  std::cout << std::fixed << std::setprecision(6);
  for (auto goal : goals) {
    candidates.emplace_back(goal, goal, 8);
    const auto result = compute_safety_path_score(map, start, goal, .1, .5, 1., 2., 99);
    std::cout << "Safety " << char('A' + candidates.size() - 1) << " " << goal.first << " "
              << goal.second << " " << result.reachable << " " << result.path_length_m << " "
              << result.clearance_cost << " " << result.path_length_m + result.clearance_cost << '\n';
  }
  core.params.selection_mode = "safety";
  auto best = core.select_frontier(candidates, start);
  if (!best.frontier) {return 2;}
  auto [x, y] = frontier_position(*best.frontier);
  std::cout << "Safety winner " << x << " " << y << '\n';
  core.params.selection_mode = "observation";
  for (std::size_t i = 0; i < goals.size(); ++i) {
    std::cout << "Observation candidate " << char('A' + i) << '\n';
    if (!core.select_frontier({candidates[i]}, start).frontier) {return 3;}
  }
  std::cout << "Observation winner\n";
  if (!core.select_frontier(candidates, start).frontier) {return 4;}
}
