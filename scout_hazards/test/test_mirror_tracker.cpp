#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "scout_hazards/mirror_tracker.hpp"

using scout_hazards::MirrorEkf;
using scout_hazards::MirrorTracker;
using scout_hazards::WorldScan;
using Vec = Eigen::Vector2d;

namespace
{

const double kInf = std::numeric_limits<double>::infinity();

// A rectangular room, x in [0, 4], y in [0, 3]. A mirror covers part of the wall
// at x = 4 between y = mirror_lo and mirror_hi.
struct Room
{
  double mirror_lo{1.0}, mirror_hi{2.0};
  enum Kind {Mirror, Glass} kind{Mirror};

  // Distance from o along direction a to the room's walls.
  static double toWalls(const Vec & o, const Vec & u)
  {
    double t = kInf;
    if (u.x() > 1e-9) {t = std::min(t, (4.0 - o.x()) / u.x());}
    if (u.x() < -1e-9) {t = std::min(t, -o.x() / u.x());}
    if (u.y() > 1e-9) {t = std::min(t, (3.0 - o.y()) / u.y());}
    if (u.y() < -1e-9) {t = std::min(t, -o.y() / u.y());}
    return t;
  }

  double beam(const Vec & o, double a) const
  {
    const Vec u(std::cos(a), std::sin(a));
    const double t = toWalls(o, u);
    const Vec hit = o + t * u;
    const bool on_mirror = std::abs(hit.x() - 4.0) < 1e-6 && hit.y() >= mirror_lo &&
      hit.y() <= mirror_hi;
    if (!on_mirror) {return t;}
    if (kind == Glass) {return t + 3.0;}  // a real room behind it
    return t + toWalls(hit - 1e-6 * Vec::UnitX(), Vec(-u.x(), u.y()));  // the bounce
  }

  WorldScan scan(const Vec & o) const
  {
    WorldScan s;
    s.origin = o;
    for (int i = 0; i < 720; ++i) {
      const double a = -M_PI + i * M_PI / 360.0;
      s.angles.push_back(a);
      s.ranges.push_back(beam(o, a));
    }
    return s;
  }

  // The sonar echoes off the wall and the mirror alike.
  static double echo(const Vec & o, double yaw)
  {
    const Vec u(std::cos(yaw), std::sin(yaw));
    return toWalls(o, u);
  }
};

// Drives along y in front of the mirror, sweeping the sonar.
MirrorTracker survey(const Room & room, double x = 3.0)
{
  MirrorTracker tracker;
  for (double y = 1.2; y <= 1.8; y += 0.01) {
    const Vec o(x, y);
    const WorldScan scan = room.scan(o);
    for (const double yaw : {-0.26, 0.0, 0.26}) {
      tracker.addEcho(o, yaw, 0.13, Room::echo(o, yaw), scan);
    }
    tracker.addScan(scan);
  }
  return tracker;
}

}  // namespace

TEST(MirrorEkf, JacobianMatchesNumericDerivative)
{
  const Vec o(0.4, -0.3);
  for (const double yaw : {0.05, 0.6, -0.6}) {
    const MirrorEkf ekf(2.0, 0.1, 0.1, 0.1);
    Eigen::RowVector2d H;
    ASSERT_TRUE(ekf.expectedEcho(o, yaw, 0.13, 1.2, &H).has_value());
    const double h = 1e-6;
    const auto at = [&](double rho, double alpha) {
        return *MirrorEkf(rho, alpha, 0.1, 0.1).expectedEcho(o, yaw, 0.13, 1.2);
      };
    EXPECT_NEAR(H(0), (at(2.0 + h, 0.1) - at(2.0 - h, 0.1)) / (2 * h), 1e-5) << yaw;
    EXPECT_NEAR(H(1), (at(2.0, 0.1 + h) - at(2.0, 0.1 - h)) / (2 * h), 1e-5) << yaw;
  }
}

TEST(MirrorEkf, EchoesFromSeveralPlacesFindThePlane)
{
  // truly at x = 2 (alpha 0); starts 10 cm and 0.2 rad off
  MirrorEkf ekf(2.1, 0.2, 0.2, 0.3);
  for (double y = -0.6; y <= 0.6; y += 0.1) {
    const Vec o(1.0, y);
    ASSERT_EQ(ekf.updateEcho(o, 0.0, 0.13, 1.0, 1e-4, 1.2, 25.0), MirrorEkf::Update::Used);
  }
  EXPECT_NEAR(ekf.rho(), 2.0, 0.01);
  EXPECT_NEAR(ekf.alpha(), 0.0, 0.02);
}

TEST(MirrorEkf, LidarPointsOnThePlaneNarrowItFurther)
{
  MirrorEkf ekf(2.03, 0.05, 0.05, 0.1);
  for (double y = -0.5; y <= 0.5; y += 0.05) {
    ekf.updatePoint({2.0, y}, 1e-4, 25.0);
  }
  EXPECT_NEAR(ekf.rho(), 2.0, 0.005);
  EXPECT_NEAR(ekf.alpha(), 0.0, 0.01);
  EXPECT_LT(ekf.covariance()(1, 1), 0.01 * 0.01 * 25.0);
}

TEST(MirrorEkf, ReflectedPairsPinThePlaneDown)
{
  // truly x = 2; starts 5 cm and 3 degrees off
  MirrorEkf ekf(2.05, 0.05, 0.1, 0.1);
  for (double y = -1.0; y <= 1.0; y += 0.1) {
    const Vec real(0.5, y + 0.3);
    const Vec phantom(3.5, y + 0.3);  // its reflection across x = 2
    ekf.updateReflection(phantom, real, 1e-4, 25.0);
  }
  EXPECT_NEAR(ekf.rho(), 2.0, 0.005);
  EXPECT_NEAR(ekf.alpha(), 0.0, 0.003);
}

TEST(MirrorEkf, IgnoresAnEchoFromSomethingInFrontOfThePlane)
{
  MirrorEkf ekf(2.0, 0.0, 0.01, 0.01);
  EXPECT_EQ(ekf.updateEcho({1.0, 0.0}, 0.0, 0.13, 0.5, 1e-4, 1.2, 6.63), MirrorEkf::Update::Gated);
  EXPECT_DOUBLE_EQ(ekf.rho(), 2.0);
}

TEST(MirrorTracker, FindsAMirrorAndMeasuresIt)
{
  const MirrorTracker tracker = survey(Room{});
  ASSERT_EQ(tracker.tracks().size(), 1u);
  const auto & t = tracker.tracks()[0];
  EXPECT_TRUE(t.confirmed) << "ratio " << t.reflectRatio() << " echoes " << t.echoes;
  EXPECT_NEAR(std::abs(t.plane.rho()), 4.0, 0.02);
  EXPECT_NEAR(std::abs(std::cos(t.plane.alpha())), 1.0, 0.002);
  const double lo = std::min(t.end(t.s_min).y(), t.end(t.s_max).y());
  const double hi = std::max(t.end(t.s_min).y(), t.end(t.s_max).y());
  EXPECT_NEAR(lo, 1.0, 0.1);
  EXPECT_NEAR(hi, 2.0, 0.1);
}

TEST(MirrorTracker, FindsAMirrorItFirstSawTilted)
{
  // echoes only from in front of one spot: the plane starts out badly turned
  const Room room;
  MirrorTracker tracker;
  const Vec o(3.0, 1.5);
  const WorldScan scan = room.scan(o);
  for (int k = 0; k < 12; ++k) {
    const Vec p(3.0, 1.38 + 0.02 * k);  // tiny moves
    // fake a tilted wall: echoes 2 mm longer per cm sideways
    tracker.addEcho(p, 0.0, 0.13, 1.0 + 0.2 * (p.y() - 1.5), room.scan(p));
  }
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_GT(std::abs(std::sin(tracker.tracks()[0].plane.alpha())), 0.15);  // ~11 deg off
  for (int i = 0; i < 60; ++i) {
    const Vec p(3.0, 1.2 + 0.01 * i);
    tracker.addEcho(p, 0.0, 0.13, Room::echo(p, 0.0), room.scan(p));
    tracker.addScan(room.scan(p));
  }
  const auto & t = tracker.tracks()[0];
  EXPECT_NEAR(std::abs(std::cos(t.plane.alpha())), 1.0, 0.002);
  EXPECT_TRUE(t.confirmed) << "ratio " << t.reflectRatio();
}

TEST(MirrorTracker, GlassIsNotAMirror)
{
  Room room;
  room.kind = Room::Glass;
  MirrorTracker tracker = survey(room);
  for (const auto & t : tracker.tracks()) {
    EXPECT_FALSE(t.confirmed) << "reflect ratio " << t.reflectRatio();
  }
  // and after a good look, it's settled
  for (int i = 0; i < 120; ++i) {tracker.addScan(room.scan({3.0, 1.5}));}
  ASSERT_FALSE(tracker.tracks().empty());
  EXPECT_TRUE(tracker.tracks()[0].rejected);
}

TEST(MirrorTracker, EchoesFarAlongTheLineStartTheirOwnPlane)
{
  MirrorTracker tracker;
  WorldScan empty;  // the lidar sees nothing: every echo disagrees
  empty.origin = {0.0, 0.0};
  for (int i = 0; i < 720; ++i) {
    empty.angles.push_back(-M_PI + i * M_PI / 360.0);
    empty.ranges.push_back(kInf);
  }
  // two short surfaces on the same line x = 1, two meters apart
  for (const double y0 : {0.0, 2.0}) {
    for (int k = 0; k < 8; ++k) {
      const Vec o(0.0, y0 - 0.1 + 0.03 * k);
      empty.origin = o;
      tracker.addEcho(o, 0.0, 0.13, 1.0, empty);
    }
  }
  ASSERT_EQ(tracker.tracks().size(), 2u);
  for (const auto & t : tracker.tracks()) {EXPECT_LT(t.echo_s_max - t.echo_s_min, 0.3);}
}

TEST(MirrorTracker, SoundGoingThroughTheGlassUnconfirmsIt)
{
  const Room room;
  MirrorTracker tracker = survey(room);
  ASSERT_TRUE(tracker.tracks()[0].confirmed);
  // it was a doorway after all: pings straight at it echo off the room beyond
  for (int k = 0; k < 60; ++k) {
    const Vec o(3.0, 1.3 + 0.4 * k / 60.0);
    tracker.addEcho(o, 0.0, 0.13, 1.8, room.scan(o));
  }
  tracker.addScan(room.scan({3.0, 1.5}));
  EXPECT_FALSE(tracker.tracks()[0].confirmed) << tracker.tracks()[0].throughShare();
}

TEST(MirrorTracker, APlainWallStartsNothing)
{
  Room room;
  room.mirror_lo = room.mirror_hi = -1.0;
  EXPECT_TRUE(survey(room).tracks().empty());
}

TEST(MirrorTracker, CleaningCutsBeamsOffAtTheGlass)
{
  const Room room;
  const MirrorTracker tracker = survey(room);
  WorldScan scan = room.scan({3.0, 1.5});
  EXPECT_GT(tracker.clean(scan), 10);
  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    const Vec u(std::cos(scan.angles[i]), std::sin(scan.angles[i]));
    const Vec p = scan.origin + scan.ranges[i] * u;
    EXPECT_LE(p.x(), 4.08) << "beam " << i << " still ends behind the mirror";
  }
}
