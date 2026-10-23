#include <gtest/gtest.h>

#include "scout_explore/frontier_search.hpp"

using scout_explore::findFrontiers;
using scout_explore::Grid;
using scout_explore::SearchParams;

namespace
{
// 4 x 3 m at 5 cm; walls around; x < 2 m known free, the rest unknown
Grid room()
{
  Grid g;
  g.width = 80;
  g.height = 60;
  g.resolution = 0.05;
  g.data.assign(g.width * g.height, -1);
  for (int y = 0; y < g.height; ++y) {
    for (int x = 0; x < g.width; ++x) {
      if (x < 40) {g.data[g.index(x, y)] = 0;}
      if (y == 0 || y == g.height - 1 || x == 0) {g.data[g.index(x, y)] = 100;}
    }
  }
  return g;
}
}  // namespace

TEST(FrontierSearch, FindsTheBoundaryOfTheKnownArea)
{
  Grid g = room();
  auto r = findFrontiers(g, 0.5, 1.5, SearchParams{});
  ASSERT_TRUE(r.start_found);
  ASSERT_FALSE(r.frontiers.empty());
  double total = 0;
  for (const auto & f : r.frontiers) {
    EXPECT_NEAR(f.centroid_x, 1.975, 0.06);  // last known column
    EXPECT_LT(f.goal_x, 1.975);               // backed off into known space
    EXPECT_GT(f.unknown_m2, 0.5);
    total += f.size_m;
  }
  EXPECT_NEAR(total, 2.9, 0.15);              // the full 3 m minus the walls
  EXPECT_GT(r.frontiers.size(), 1u);          // split into pieces <= 1.2 m
  EXPECT_NEAR(r.known_m2, 2.0 * 3.0 + 2 * 2.0 * 0.05, 0.01);  // + the wall rows beyond x = 2
}

TEST(FrontierSearch, LethalLineHidesTheFrontierBehindIt)
{
  Grid g = room();
  // a hazard line from wall to wall at x = 1.0 m
  for (int y = 0; y < g.height; ++y) {g.data[g.index(20, y)] = 100;}
  auto r = findFrontiers(g, 0.5, 1.5, SearchParams{});
  EXPECT_TRUE(r.frontiers.empty());
  // a gap in the line makes it reachable again
  for (int y = 25; y < 35; ++y) {g.data[g.index(20, y)] = 0;}
  r = findFrontiers(g, 0.5, 1.5, SearchParams{});
  EXPECT_FALSE(r.frontiers.empty());
  for (const auto & f : r.frontiers) {EXPECT_GT(f.path_m, 1.4);}
}

TEST(FrontierSearch, TinyGapsAreNoise)
{
  Grid g;
  g.width = g.height = 40;
  g.resolution = 0.05;
  g.data.assign(g.width * g.height, 0);
  g.data[g.index(30, 30)] = -1;  // one unknown cell: 4 frontier cells around it
  auto r = findFrontiers(g, 0.5, 0.5, SearchParams{});
  EXPECT_TRUE(r.frontiers.empty());
}

TEST(FrontierSearch, StartsFromANearbyCellWhenTheRobotIsInInflation)
{
  Grid g = room();
  for (int y = 28; y < 33; ++y) {
    for (int x = 8; x < 13; ++x) {g.data[g.index(x, y)] = 99;}  // inscribed around the robot
  }
  auto r = findFrontiers(g, 0.5, 1.5, SearchParams{});
  EXPECT_TRUE(r.start_found);
  EXPECT_FALSE(r.frontiers.empty());
}
