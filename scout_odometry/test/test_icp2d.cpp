#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

#include "scout_odometry/icp2d.hpp"

using scout_odometry::align;
using scout_odometry::IcpParams;
using scout_odometry::Keyframe;
using scout_odometry::Points;
using scout_odometry::Pose2;

namespace
{

struct Seg
{
  double x1, y1, x2, y2;
};

// A 360-beam scan of the segments from pose, in the robot frame.
Points scan(const std::vector<Seg> & segs, const Pose2 & pose, double noise, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> nd(0.0, noise);
  Points pts;
  for (int i = 0; i < 360; ++i) {
    const double a = -M_PI + i * 2 * M_PI / 359;
    const double wa = pose.th + a;
    const double dx = std::cos(wa), dy = std::sin(wa);
    double best = 12.0;
    for (const auto & s : segs) {
      const double ex = s.x2 - s.x1, ey = s.y2 - s.y1;
      const double den = dx * ey - dy * ex;
      if (std::abs(den) < 1e-12) {continue;}
      const double ax = s.x1 - pose.x, ay = s.y1 - pose.y;
      const double t = (ax * ey - ay * ex) / den;
      const double u = (ax * dy - ay * dx) / den;
      if (t > 0 && u >= 0 && u <= 1 && t < best) {best = t;}
    }
    if (best < 12.0 && best > 0.15) {
      const double r = best + nd(rng);
      pts.emplace_back(r * std::cos(a), r * std::sin(a));
    }
  }
  return pts;
}

std::vector<Seg> room()
{
  return {{0, 0, 5, 0}, {5, 0, 5, 4}, {5, 4, 0, 4}, {0, 4, 0, 0},
    {2, 1.5, 2.8, 1.5}, {2.8, 1.5, 2.8, 2.0}, {2.8, 2.0, 2, 2.0}, {2, 2.0, 2, 1.5},
    {3.5, 3.0, 4.2, 3.4}};
}

}  // namespace

TEST(Icp2d, ComposeInverse)
{
  Pose2 a{1.0, 2.0, 0.7};
  Pose2 id = scout_odometry::compose(a, scout_odometry::inverse(a));
  EXPECT_NEAR(id.x, 0.0, 1e-12);
  EXPECT_NEAR(id.y, 0.0, 1e-12);
  EXPECT_NEAR(id.th, 0.0, 1e-12);
}

TEST(Icp2d, RecoversMotionInARoom)
{
  const Pose2 a{1.0, 1.0, 0.1};
  const Pose2 b{1.12, 1.05, 0.22};  // 13 cm and 7 degrees later
  Keyframe kf;
  kf.build(scan(room(), a, 0.01, 1), 0.3, 0.10);
  const Points cur = scan(room(), b, 0.01, 2);
  const Pose2 truth = scout_odometry::compose(scout_odometry::inverse(a), b);
  IcpParams p;
  auto r = align(kf, cur, Pose2{}, p);  // no prediction at all
  ASSERT_TRUE(r.ok);
  EXPECT_FALSE(r.degenerate);
  EXPECT_NEAR(r.pose.x, truth.x, 0.01);
  EXPECT_NEAR(r.pose.y, truth.y, 0.01);
  EXPECT_NEAR(r.pose.th, truth.th, 0.005);
  EXPECT_GT(r.inlier_ratio, 0.8);
  EXPECT_LT(r.cov(0, 0), 1e-3);
}

TEST(Icp2d, CorridorIsDegenerateAlongItsAxis)
{
  // two long parallel walls: nothing tells you how far along you moved
  std::vector<Seg> corridor = {{-30, -0.6, 30, -0.6}, {-30, 0.6, 30, 0.6}};
  const Pose2 a{0.0, 0.0, 0.0};
  const Pose2 b{0.10, 0.03, 0.02};
  Keyframe kf;
  kf.build(scan(corridor, a, 0.005, 3), 0.3, 0.10);
  const Points cur = scan(corridor, b, 0.005, 4);
  IcpParams p;
  const Pose2 guess{0.06, 0.0, 0.0};  // the prediction says 6 cm
  auto r = align(kf, cur, guess, p);
  EXPECT_TRUE(r.degenerate);
  EXPECT_NEAR(std::abs(r.degenerate_dir.x()), 1.0, 0.05);
  EXPECT_NEAR(r.pose.x, 0.06, 0.01);    // kept the prediction along the corridor
  EXPECT_NEAR(r.pose.y, 0.03, 0.01);    // but fixed the sideways offset
  EXPECT_NEAR(r.pose.th, 0.02, 0.005);  // and the heading
  EXPECT_GT(r.cov(0, 0), 0.5);          // and says it doesn't know x
}

TEST(Icp2d, RejectsClutter)
{
  Keyframe kf;
  kf.build(scan(room(), Pose2{1.0, 1.0, 0.0}, 0.01, 5), 0.3, 0.10);
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u(-4.0, 4.0);
  Points junk;
  for (int i = 0; i < 300; ++i) {junk.emplace_back(u(rng), u(rng));}
  auto r = align(kf, junk, Pose2{}, IcpParams{});
  EXPECT_FALSE(r.ok);
}

TEST(Icp2d, SparseFarWallsStillGetNormals)
{
  // a 10 x 8 m hall: beams 10-15 cm apart on the far walls
  std::vector<Seg> hall = {{0, 0, 10, 0}, {10, 0, 10, 8}, {10, 8, 0, 8}, {0, 8, 0, 0}};
  Keyframe kf;
  kf.build(scan(hall, Pose2{5.0, 4.0, 0.0}, 0.01, 8), 0.3, 0.10);
  EXPECT_GT(kf.validCount(), 0.8 * kf.points().size());
}

TEST(Icp2d, ConvergesFromABadGuess)
{
  // the prediction is off by 12 cm sideways and 5 cm forward: ICP must still
  // land on the truth, not stop halfway when the correspondence gate shrinks
  const Pose2 a{1.0, 1.0, 0.0};
  const Pose2 b{1.02, 1.0, 0.004};
  Keyframe kf;
  kf.build(scan(room(), a, 0.01, 11), 0.3, 0.10);
  const Points cur = scan(room(), b, 0.01, 12);
  const Pose2 truth = scout_odometry::compose(scout_odometry::inverse(a), b);
  for (const Pose2 & err : {Pose2{0.0, 0.12, 0.0}, Pose2{0.05, -0.12, 0.0},
      Pose2{-0.05, 0.10, 0.04}})
  {
    const Pose2 guess{truth.x + err.x, truth.y + err.y, truth.th + err.th};
    auto r = align(kf, cur, guess, IcpParams{});
    EXPECT_TRUE(r.ok);
    EXPECT_NEAR(r.pose.x, truth.x, 0.01) << "guess error " << err.x << "," << err.y;
    EXPECT_NEAR(r.pose.y, truth.y, 0.01) << "guess error " << err.x << "," << err.y;
    EXPECT_NEAR(r.pose.th, truth.th, 0.005);
  }
}
