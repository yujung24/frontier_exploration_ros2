#include <iostream>
#include <geometry_msgs/msg/pose.hpp>
#include "frontier_exploration_ros2/frontier_search.hpp"

int main() {
  using namespace frontier_exploration_ros2;
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.width = 160;
  grid.info.height = 100;
  grid.info.resolution = 0.05f;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(grid.info.width * grid.info.height, 0);
  for (int y = 0; y < 100; ++y) {
    for (int x = 0; x < 160; ++x) {
      if (x >= 80) grid.data[y * 160 + x] = -1;
      if (x == 79 && y < 62) grid.data[y * 160 + x] = 100;
    }
  }
  OccupancyGrid2d map(grid);
  for (auto y : {1.55, 3.50}) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = 3.55;
    pose.position.y = y;
    pose.orientation.w = 1.0;
    auto gain = compute_visible_reveal_gain(pose, map, map, std::nullopt, 2.5, 360, 5,
                                           std::nullopt, true);
    if (!gain) return 1;
    std::cout << std::llround(gain->visible_unknown_area_m2 / (grid.info.resolution * grid.info.resolution))
              << '\n';
  }
}
