// Frontier search on a costmap, without ROS (unit-tested in test/).
//
// One Dijkstra pass from the robot over traversable cells gives, at once,
// which frontier cells are reachable and how far each is by path, so a
// frontier behind a wall, a drop-off line or a tape boundary (all lethal in
// the costmap) is never chosen.
#ifndef SCOUT_EXPLORE__FRONTIER_SEARCH_HPP_
#define SCOUT_EXPLORE__FRONTIER_SEARCH_HPP_

#include <cstdint>
#include <vector>

namespace scout_explore
{

// nav_msgs/OccupancyGrid as published by a Nav2 costmap:
// -1 unknown, 0 free, 1..98 inflation, 99 inscribed, 100 lethal.
struct Grid
{
  int width{0};
  int height{0};
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
  std::vector<int8_t> data;

  bool inBounds(int x, int y) const {return x >= 0 && y >= 0 && x < width && y < height;}
  int index(int x, int y) const {return y * width + x;}
  void worldToCell(double wx, double wy, int & cx, int & cy) const;
  void cellToWorld(int cx, int cy, double & wx, double & wy) const;
};

struct SearchParams
{
  int max_traversable{98};       // cells above this (inscribed, lethal) block travel
  double cost_weight{2.0};       // path cost multiplier at cost 98 (prefers open floor)
  double min_frontier_size{0.20};  // m of frontier, smaller ones are noise
  double max_frontier_length{1.2}; // longer frontiers are split into pieces
  int max_goal_cost{60};         // goals stay out of the walls' inflation
  double goal_backoff{0.15};     // pull the goal this far back into known space
  double info_radius{1.0};       // unknown area counted around a frontier
  double min_unknown_area{0.08}; // m2 behind a frontier; less is map speckle
  double start_search_radius{0.5};  // if the robot's own cell is blocked
};

struct Frontier
{
  double goal_x{0.0}, goal_y{0.0};          // where to send the robot (known, low cost)
  double centroid_x{0.0}, centroid_y{0.0};
  double size_m{0.0};                       // frontier length
  double path_m{0.0};                       // cost-weighted path length from the robot
  double unknown_m2{0.0};                   // unknown area within info_radius
  std::vector<std::pair<double, double>> cells;  // frontier cell centers (for display)
};

struct SearchResult
{
  std::vector<Frontier> frontiers;
  double known_m2{0.0};
  bool start_found{false};
};

SearchResult findFrontiers(const Grid & g, double robot_x, double robot_y, const SearchParams & p);

}  // namespace scout_explore

#endif  // SCOUT_EXPLORE__FRONTIER_SEARCH_HPP_
