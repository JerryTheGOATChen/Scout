#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <variant>
#include <vector>

#include "scout_base/motor_model.hpp"
#include "scout_base/protocol.hpp"

namespace proto = scout_base::protocol;
using scout_base::HeadingCorrection;
using scout_base::MotorModel;
using scout_base::SideModel;
using scout_base::YawRateController;

namespace
{

// A frame without the newline, as parseLine() gets it.
std::string frame(const std::string & body)
{
  std::string f = proto::frame(body);
  f.pop_back();
  return f;
}

MotorModel model(SideModel l, SideModel r, double track, int max_pwm = 255, double boost = 0.0)
{
  MotorModel m;
  m.left = l;
  m.right = r;
  m.track_width = track;
  m.max_pwm = max_pwm;
  m.turn_boost_pwm = boost;
  return m;
}

}  // namespace

TEST(Protocol, EncodeMatchesFirmwareChecksum)
{
  // same body the firmware unit tests use
  EXPECT_EQ(proto::motorCommand(100, -50), frame("M,100,-50") + "\n");
  EXPECT_EQ(proto::motorCommand(0, 0).rfind("$M,0,0*", 0), 0u);
}

TEST(Protocol, ParseTelemetryUnpacksClasses)
{
  const int cls = 3 | (0 << 2) | (2 << 4) | (3 << 8);
  const auto msg = proto::parseLine(
    frame("T,1234,0,1,980,0,1," + std::to_string(cls) + ",3,-40,40,7400"));
  const auto & t = std::get<proto::Telemetry>(msg);
  EXPECT_EQ(t.ir_raw, (std::array<int, 5>{0, 1, 980, 0, 1}));
  EXPECT_EQ(t.ir_class, (std::array<uint8_t, 5>{proto::IR_DARK, proto::IR_FLOOR,
      proto::IR_VOID, proto::IR_FLOOR, proto::IR_DARK}));
  EXPECT_TRUE(t.has(proto::FLAG_DROP) && t.has(proto::FLAG_FWD_BLOCKED));
  EXPECT_EQ(t.flagNames(), (std::vector<std::string>{"DROP", "FWD_BLOCKED"}));
  EXPECT_EQ(t.pwm_left, -40);
  EXPECT_EQ(t.pwm_right, 40);
  EXPECT_EQ(t.vbat_mv, 7400);
}

TEST(Protocol, ParseSonar)
{
  const auto s = std::get<proto::SonarReading>(proto::parseLine(frame("R,99,-1500,499")));
  EXPECT_NEAR(s.angle_rad, -15.0 * M_PI / 180.0, 1e-12);
  ASSERT_TRUE(s.range_m.has_value());
  EXPECT_NEAR(*s.range_m, 0.499, 1e-12);
  EXPECT_FALSE(std::get<proto::SonarReading>(proto::parseLine(frame("R,99,0,0"))).range_m);
}

TEST(Protocol, ParseHelloAndConfig)
{
  const auto h = std::get<proto::Hello>(proto::parseLine(frame("H,1.0.0,1,4,7")));
  EXPECT_EQ(h.profile, 4);
  EXPECT_TRUE(h.analog_ir && h.has_vbat && h.has_button);
  EXPECT_FALSE(h.corner_ir);
  EXPECT_TRUE(std::get<proto::Hello>(proto::parseLine(frame("H,1.0.0,1,3,8"))).corner_ir);
  const auto k = std::get<proto::ConfigEcho>(proto::parseLine(frame("K,IRL,300")));
  EXPECT_EQ(k.key, "IRL");
  EXPECT_EQ(k.value, 300);
}

class BadFrame : public ::testing::TestWithParam<std::string> {};

TEST_P(BadFrame, Throws)
{
  EXPECT_THROW(proto::parseLine(GetParam()), proto::ProtocolError);
}

INSTANTIATE_TEST_SUITE_P(
  Protocol, BadFrame, ::testing::Values(
    "$T,1,2,3*00",       // bad checksum
    "T,1,2,3",           // no $
    frame("T,1,2"),      // wrong field count
    frame("Z,1"),        // unknown
    frame("R,1,a,3")));  // not a number

TEST(Protocol, LineAssemblerHandlesSplitAndNoise)
{
  proto::LineAssembler a;
  const std::string full = frame("W,2") + "\n";
  EXPECT_TRUE(a.feed(std::string("\x00garbage", 8) + full.substr(0, 4)).empty());
  EXPECT_EQ(a.feed(full.substr(4) + "noise\n" + full),
    (std::vector<std::string>{frame("W,2"), frame("W,2")}));
}

TEST(MotorModel, RoundTrip)
{
  const auto m = model({60, 0.002}, {70, 0.0025}, 0.2);
  const auto [pl, pr] = m.pwmForTwist(0.2, 0.0);
  EXPECT_EQ(pl, std::lround(60 + 0.2 / 0.002));
  EXPECT_EQ(pr, std::lround(70 + 0.2 / 0.0025));
  const auto [v, w] = m.twistForPwm(pl, pr);
  EXPECT_NEAR(v, 0.2, 2e-3);
  EXPECT_LT(std::abs(w), 0.02);
  EXPECT_EQ(m.pwmForTwist(0.0, 0.0), std::make_pair(0, 0));
}

TEST(MotorModel, SaturatesKeepingRatio)
{
  const auto m = model({50, 0.002}, {50, 0.002}, 0.2, 255);
  const auto [pl, pr] = m.pwmForTwist(0.5, 1.0);
  EXPECT_EQ(std::max(std::abs(pl), std::abs(pr)), 255);
  EXPECT_GT(pr, pl);
  EXPECT_GT(pl, 0);
}

TEST(MotorModel, TurnBoostOnlyInPlace)
{
  const auto m = model({50, 0.002}, {50, 0.002}, 0.2, 255, 30);
  const auto [pl, pr] = m.pwmForTwist(0.0, 1.0);
  EXPECT_EQ(pl, -std::lround(80 + 0.1 / 0.002));
  EXPECT_EQ(pr, std::lround(80 + 0.1 / 0.002));
  EXPECT_EQ(m.pwmForTwist(0.2, 0.5).first, std::lround(50 + 0.15 / 0.002));
}

TEST(YawRateController, CorrectsTowardCommand)
{
  YawRateController p(1.0, 0.0, 1.0, 1.0);
  EXPECT_LT(p.update(0.0, 0.2, 0.02), 0.0);  // drifting left: steer right
  YawRateController i(0.0, 10.0, 0.05, 1.0);
  double out = 0.0;
  for (int k = 0; k < 100; ++k) {out = i.update(0.0, 0.2, 0.02);}
  EXPECT_NEAR(out, -0.5, 1e-9);  // integral clamped at i_limit
}

TEST(HeadingCorrection, GyroLoopResetsWhenStoppedLidarTrimDoesNot)
{
  HeadingCorrection h({1.0, 2.0}, {0.0, 0.5}, 0.4, 1.0);
  // without a gyro: the car drifts right (-0.1 rad/s) while told to go straight
  double w = 0.0;
  for (int i = 0; i < 100; ++i) {w = h.update(0.2, 0.0, std::nullopt, -0.1, 0.02);}
  EXPECT_GT(w, 0.05);  // learned to steer left
  h.stopped();
  EXPECT_NEAR(h.update(0.2, 0.0, std::nullopt, -0.1, 0.02), w, 0.01);  // kept
  // turning in place has its own trim, untouched by the straight-line one
  EXPECT_NEAR(h.update(0.0, 1.0, std::nullopt, 1.0, 0.02), 1.0, 1e-9);
  // the gyro loop wins when there is a gyro, and starts fresh after a stop
  h.update(0.2, 0.0, -0.1, std::nullopt, 0.02);
  h.stopped();
  EXPECT_NEAR(h.update(0.2, 0.0, 0.0, std::nullopt, 0.02), 0.0, 1e-9);
  h.reset();
  EXPECT_NEAR(h.update(0.2, 0.0, std::nullopt, 0.0, 0.02), 0.0, 1e-9);
}
