#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <optional>

#include "scout_odometry/motion_prior.hpp"

using scout_odometry::MotionPrior;
using scout_odometry::Rates;

TEST(MotionPrior, CommandChangeShowsUpBeforeTheLidarSeesIt)
{
  MotionPrior p;
  // driving straight at 0.2 m/s for a while, commanded 0.25 (the model is off)
  for (int i = 0; i < 50; ++i) {p.update(Rates{0.2, 0.0}, Rates{0.25, 0.0}, std::nullopt);}
  EXPECT_NEAR(p.predict(Rates{0.25, 0.0}, std::nullopt).v, 0.2, 1e-6);
  // the command starts a left turn: the prediction turns at once, by the change
  const Rates r = p.predict(Rates{0.25, 1.0}, std::nullopt);
  EXPECT_NEAR(r.w, 1.0, 1e-6);
  EXPECT_NEAR(r.v, 0.2, 1e-6);
}

TEST(MotionPrior, SmoothsAnAlternatingMeasurement)
{
  // the failure it exists for: a turn rate flipping sign every scan
  MotionPrior p;
  double worst = 0.0;
  for (int i = 0; i < 40; ++i) {
    p.update(Rates{0.1, (i % 2) ? 0.4 : -0.4}, std::nullopt, std::nullopt);
    worst = std::max(worst, std::abs(p.predict(std::nullopt, std::nullopt).w));
  }
  EXPECT_LT(worst, 0.2);  // half the swing at most
}

TEST(MotionPrior, FailedMatchesDecayAndGyroWins)
{
  MotionPrior p;
  for (int i = 0; i < 50; ++i) {p.update(Rates{0.2, 0.5}, std::nullopt, std::nullopt);}
  p.update(std::nullopt, std::nullopt, std::nullopt);
  EXPECT_NEAR(p.rates().v, 0.16, 1e-3);
  EXPECT_NEAR(p.predict(std::nullopt, 0.9).w, 0.9, 1e-9);
  // no command over an interval: the reference is dropped, so a later
  // command can't be compared against a stale one
  p.update(Rates{0.2, 0.5}, std::nullopt, std::nullopt);
  EXPECT_NEAR(p.predict(Rates{1.0, 1.0}, std::nullopt).w, p.rates().w, 1e-9);
}
