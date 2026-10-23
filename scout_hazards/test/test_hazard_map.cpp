#include <gtest/gtest.h>

#include <cmath>

#include "scout_hazards/hazard_map.hpp"

using scout_hazards::HazardMap;

TEST(HazardMap, DeduplicatesPerCellAndType)
{
  HazardMap m(0.025);
  EXPECT_TRUE(m.add(1.001, 2.001, scout_hazards::HAZARD_CLIFF));
  EXPECT_FALSE(m.add(1.010, 2.010, scout_hazards::HAZARD_CLIFF));  // same cell
  EXPECT_TRUE(m.add(1.010, 2.010, scout_hazards::HAZARD_TAPE));    // other type
  EXPECT_FALSE(m.add(0, 0, scout_hazards::HAZARD_SONAR));          // sonar only via evidence
  EXPECT_EQ(m.size(), 2u);
}

TEST(HazardMap, LineCoversItsLength)
{
  HazardMap m(0.025);
  // 32 cm across x = 1.0, two rows
  const size_t n = m.addLine(1.0, 0.0, 0.0, 1.0, 0.16, scout_hazards::HAZARD_BOUNDARY, 2, 1.0, 0.0);
  EXPECT_GE(n, 2u * 12u);
  double ymin = 1e9, ymax = -1e9;
  for (const auto & h : m.all()) {
    ymin = std::min(ymin, h.y);
    ymax = std::max(ymax, h.y);
  }
  EXPECT_NEAR(ymax - ymin, 0.32, 0.03);
}

TEST(HazardMap, SonarNeedsRepeatedEvidenceAndCanForget)
{
  HazardMap m(0.025);
  m.sonarHit(2.0, 1.0, 1.0);
  m.sonarHit(2.0, 1.0, 1.0);
  EXPECT_FALSE(m.updateSonar());
  EXPECT_EQ(m.count(scout_hazards::HAZARD_SONAR), 0u);
  m.sonarHit(2.0, 1.0, 1.0);
  EXPECT_TRUE(m.updateSonar());
  EXPECT_EQ(m.count(scout_hazards::HAZARD_SONAR), 1u);
  // the obstacle moved: beams now pass through that cell
  for (int i = 0; i < 7; ++i) {m.sonarMiss(2.0, 1.0);}
  EXPECT_TRUE(m.updateSonar());
  EXPECT_EQ(m.count(scout_hazards::HAZARD_SONAR), 0u);
}

TEST(HazardMap, YamlRoundTrip)
{
  HazardMap m(0.025);
  m.add(1.0, 2.0, scout_hazards::HAZARD_CLIFF);
  m.add(-0.5, 0.25, scout_hazards::HAZARD_TAPE);
  for (int i = 0; i < 4; ++i) {m.sonarHit(3.0, 3.0, 1.0);}
  m.updateSonar();
  const std::string y = m.toYaml("map");
  HazardMap n(0.025);
  std::string frame;
  ASSERT_TRUE(n.fromYaml(y, &frame));
  EXPECT_EQ(frame, "map");
  EXPECT_EQ(n.count(scout_hazards::HAZARD_CLIFF), 1u);
  EXPECT_EQ(n.count(scout_hazards::HAZARD_TAPE), 1u);
  EXPECT_EQ(n.count(scout_hazards::HAZARD_SONAR), 1u);
}
