#include <gtest/gtest.h>

#include <array>
#include <vector>

#include "scout_interfaces/msg/base_state.hpp"
#include "scout_interfaces/msg/drop_event.hpp"
#include "scout_mission/classify.hpp"

using scout_interfaces::msg::BaseState;
using scout_interfaces::msg::DropEvent;
using scout_mission::classify;

namespace
{

constexpr uint8_t F = BaseState::IR_FLOOR, L = BaseState::IR_LINE, V = BaseState::IR_VOID,
  D = BaseState::IR_DARK;

std::array<uint8_t, 5> cls(std::vector<uint8_t> v)
{
  v.resize(5, F);
  return {v[0], v[1], v[2], v[3], v[4]};
}

const std::vector<bool> none3(3, false), none5(5, false);
const std::array<bool, 3> no_line{false, false, false};

}  // namespace

TEST(Classify, NoChangeNoEvent)
{
  const auto c = classify(cls({F, F, F}), 3, none3, no_line, true, false);
  EXPECT_FALSE(c.kind.has_value());
  EXPECT_EQ(c.drop, none3);
}

TEST(Classify, DarkWhileDrivingIsABoundary)
{
  const auto c = classify(cls({F, D, F}), 3, none3, no_line, true, false);
  ASSERT_TRUE(c.kind.has_value());
  EXPECT_EQ(*c.kind, DropEvent::BOUNDARY);
  EXPECT_EQ(c.sensors, (std::array<bool, 5>{false, true, false, false, false}));
}

TEST(Classify, VoidIsACliffLineIsTape)
{
  EXPECT_EQ(classify(cls({V, F, F}), 3, none3, no_line, true, false).kind, DropEvent::CLIFF);
  const auto c = classify(cls({F, L, F}), 3, none3, no_line, true, false);
  EXPECT_EQ(c.kind, DropEvent::TAPE);
  EXPECT_TRUE(c.sensors[1]);
}

TEST(Classify, AllDarkWhileStandingStillIsLifted)
{
  EXPECT_EQ(classify(cls({D, D, D}), 3, none3, no_line, false, false).kind, DropEvent::LIFTED);
  // driving, but an IMU (if fitted) felt the pick-up
  EXPECT_EQ(classify(cls({D, D, D}), 3, none3, no_line, true, true).kind, DropEvent::LIFTED);
  // driving straight at an edge
  EXPECT_EQ(classify(cls({D, D, D}), 3, none3, no_line, true, false).kind, DropEvent::BOUNDARY);
}

TEST(Classify, CornerSensorCountsWhenFitted)
{
  const auto c = classify(cls({F, F, F, F, D}), 5, none5, no_line, true, false);
  EXPECT_EQ(c.kind, DropEvent::BOUNDARY);
  EXPECT_TRUE(c.sensors[4]);
  EXPECT_FALSE(classify(cls({F, F, F, F, D}), 3, none3, no_line, true, false).kind);
}
