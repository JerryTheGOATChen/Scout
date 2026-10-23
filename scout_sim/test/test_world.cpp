#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "scout_sim/world.hpp"

using scout_sim::Point;
using scout_sim::Segment;
using scout_sim::Surface;
using scout_sim::World;

namespace
{

const std::string kWorlds = WORLDS_DIR;

double rad(double deg) {return deg * M_PI / 180.0;}

}  // namespace

TEST(World, RaycastHitsNearestSegment)
{
  const std::vector<Segment> segs = {{2, -1, 2, 1}, {1, -1, 1, 1}};
  auto hit = scout_sim::raycast(0.0, 0.0, 0.0, segs, 10.0);
  EXPECT_NEAR(hit.range, 1.0, 1e-12);
  EXPECT_EQ(hit.index, 1);
  hit = scout_sim::raycast(0.0, 0.0, M_PI, segs, 10.0);
  EXPECT_TRUE(std::isinf(hit.range));
  EXPECT_EQ(hit.index, -1);
}

TEST(World, StudioHazardsAreWhereTheSensorsExpect)
{
  const World w(kWorlds + "/studio.yaml");
  EXPECT_EQ(w.floorAt(4.6, 2.0), Surface::Void);
  EXPECT_EQ(w.floorAt(3.0, 3.6), Surface::Line);
  EXPECT_EQ(w.floorAt(1.0, 1.0), Surface::Floor);
  // lidar looks through the glass, sonar sees it
  EXPECT_NEAR(w.lidar(3.0, 0.7, 0.0, 12.0), 1.6, 1e-9);  // the table behind the glass
  ASSERT_TRUE(w.sonar(3.0, 0.7, 0.0, 0.26).has_value());
  EXPECT_NEAR(*w.sonar(3.0, 0.7, 0.0, 0.26), 0.5, 1e-6);
  // the low box is invisible to the lidar but blocks the robot
  EXPECT_GT(w.lidar(1.5, 2.575, 0.0, 12.0), 1.0);
  ASSERT_TRUE(w.sonar(1.5, 2.575, 0.0, 0.26).has_value());
  EXPECT_LT(*w.sonar(1.5, 2.575, 0.0, 0.26), 0.6);
}

TEST(World, GrazingSonarGetsNoEcho)
{
  const World w(kWorlds + "/studio.yaml");
  // nearly parallel to the bottom wall: the echo bounces away
  EXPECT_FALSE(w.sonar(0.5, 0.2, rad(-8), 0.0).has_value());
  EXPECT_TRUE(w.sonar(0.5, 0.2, rad(-90), 0.0).has_value());
}

TEST(World, DockTapeUnderStart)
{
  World w(kWorlds + "/apartment.yaml");
  w.addDockTape(1.3, 1.8, 0.0);
  EXPECT_EQ(w.floorAt(1.3, 1.8), Surface::Line);
  EXPECT_EQ(w.floorAt(1.315, 1.8), Surface::Floor);  // square-cut: 1 cm past the sensors
  EXPECT_EQ(w.floorAt(0.9, 1.8), Surface::Line);
}

TEST(World, CollisionWithLowBox)
{
  const World w(kWorlds + "/studio.yaml");
  std::array<Point, 4> fp = {Point{2.3, 2.6}, Point{2.0, 2.6}, Point{2.0, 2.5}, Point{2.3, 2.5}};
  EXPECT_TRUE(w.collides(fp));
  for (auto & p : fp) {
    p.x -= 1.0;
    p.y -= 1.0;
  }
  EXPECT_FALSE(w.collides(fp));
}
