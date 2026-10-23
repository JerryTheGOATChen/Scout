#include <gtest/gtest.h>

#include <cstdio>
#include <string>
#include <vector>

#include "core/fw_core.h"

using scout_fw::Core;

namespace
{

std::string frame(const std::string & body)
{
  unsigned cs = 0;
  for (char c : body) {cs ^= static_cast<unsigned char>(c);}
  char tail[8];
  std::snprintf(tail, sizeof(tail), "*%02X\n", cs);
  return "$" + body + tail;
}

class CoreTest : public ::testing::Test
{
protected:
  void start(bool analog, bool corners = false)
  {
    scout_fw::Features f{analog, false, false, corners};
    core.begin(analog ? 4 : 3, f, 0);
    in = scout_fw::Inputs{};
    in.sonar_echo_us = -1;
    // floor everywhere: digital floor is the non-dark level (1), analog is low
    for (int i = 0; i < 3; ++i) {in.ir_raw[i] = analog ? 80 : 1;}
    in.ir_raw[3] = in.ir_raw[4] = 0;  // TCRT5000 corner modules: LOW = floor
    drain();
  }

  void send(const std::string & s)
  {
    for (char c : s) {core.feed(c);}
  }

  // Runs the core for ms milliseconds at 1 kHz, as the Uno loop does.
  void run(uint32_t ms, bool keep_alive = true)
  {
    for (uint32_t i = 0; i < ms; ++i) {
      in.now_ms = ++now;
      if (keep_alive && now % 20 == 0) {send(frame(cmd));}
      core.step(in, out);
      in.sonar_echo_us = -1;
      drain();
    }
  }

  void drain()
  {
    char buf[256];
    uint16_t n;
    while ((n = core.readTx(buf, sizeof(buf))) > 0) {
      for (uint16_t i = 0; i < n; ++i) {
        if (buf[i] == '\n') {
          lines.push_back(partial);
          partial.clear();
        } else {
          partial += buf[i];
        }
      }
    }
  }

  bool sawLineStarting(const std::string & prefix) const
  {
    for (const auto & l : lines) {
      if (l.rfind(prefix, 0) == 0) {return true;}
    }
    return false;
  }

  Core core;
  scout_fw::Inputs in{};
  scout_fw::Outputs out{};
  uint32_t now = 0;
  std::string cmd = "M,0,0";
  std::vector<std::string> lines;
  std::string partial;
};

TEST_F(CoreTest, SaysHelloOnBoot)
{
  scout_fw::Features f{false, false, false, false};
  core.begin(3, f, 0);
  drain();
  ASSERT_FALSE(lines.empty());
  EXPECT_EQ(lines[0] + "\n", frame("H," SCOUT_FW_VERSION ",1,3,0"));
}

TEST_F(CoreTest, RampsUpAndStopsAtOnce)
{
  start(false);
  cmd = "M,200,200";
  run(40);
  EXPECT_GT(out.pwm_left, 0);
  EXPECT_LT(out.pwm_left, 200);  // 1500 PWM/s: ~30 PWM after 20 ms of command
  run(300);
  EXPECT_EQ(out.pwm_left, 200);
  EXPECT_EQ(out.pwm_right, 200);
  cmd = "M,0,0";
  run(21);
  EXPECT_EQ(out.pwm_left, 0);
}

TEST_F(CoreTest, RejectsBadChecksumAcceptsBangFrames)
{
  start(false);
  send("$M,100,100*00\n");
  run(5, false);
  EXPECT_EQ(out.pwm_left, 0);
  EXPECT_TRUE(sawLineStarting("$W,2"));
  EXPECT_TRUE(core.flags() & scout_fw::FLAG_RX_ERROR);

  send("!M,100,100\n");
  run(200, false);
  EXPECT_EQ(out.pwm_left, 100);
}

TEST_F(CoreTest, WatchdogStopsMotors)
{
  start(false);
  cmd = "M,150,150";
  run(200);
  EXPECT_EQ(out.pwm_left, 150);
  run(290, false);  // last command was processed at t=199
  EXPECT_EQ(out.pwm_left, 150);
  run(15, false);
  EXPECT_EQ(out.pwm_left, 0);
  EXPECT_TRUE(core.flags() & scout_fw::FLAG_WATCHDOG);
}

TEST_F(CoreTest, DigitalDropBlocksForwardButAllowsReverse)
{
  start(false);
  cmd = "M,150,150";
  run(200);
  in.ir_raw[1] = 0;  // middle sensor goes dark
  run(3);
  EXPECT_EQ(out.pwm_left, 150);  // still debouncing (4 ms)
  run(3);
  EXPECT_EQ(out.pwm_left, 0);
  EXPECT_EQ(out.pwm_right, 0);
  EXPECT_TRUE(core.flags() & scout_fw::FLAG_DROP);
  EXPECT_TRUE(core.flags() & scout_fw::FLAG_FWD_BLOCKED);
  EXPECT_EQ(core.irClass(1), scout_fw::IR_DARK);

  cmd = "M,100,-100";  // spin: only the reversing wheel may move
  run(100);
  EXPECT_EQ(out.pwm_left, 0);
  EXPECT_EQ(out.pwm_right, -100);

  cmd = "M,-80,-80";
  run(100);
  EXPECT_EQ(out.pwm_left, -80);

  in.ir_raw[1] = 1;  // floor again: clears after 50 ms
  run(40);
  EXPECT_TRUE(core.flags() & scout_fw::FLAG_DROP);
  run(20);
  EXPECT_FALSE(core.flags() & scout_fw::FLAG_DROP);
  cmd = "M,90,90";
  run(200);
  EXPECT_EQ(out.pwm_left, 90);
}

TEST_F(CoreTest, OverrideLetsTheHostCreepOverALine)
{
  start(false);
  in.ir_raw[0] = in.ir_raw[1] = in.ir_raw[2] = 0;  // parked on the dock tape
  cmd = "M,200,200";
  run(100);
  EXPECT_EQ(out.pwm_left, 0);
  send(frame("O,1000"));
  run(300);
  EXPECT_EQ(out.pwm_left, 130);  // creep cap
  EXPECT_TRUE(core.flags() & scout_fw::FLAG_OVERRIDE);
  run(800);
  EXPECT_EQ(out.pwm_left, 0);  // override expired, still on the tape
}

TEST_F(CoreTest, AnalogClassesSeparateTapeFromDropOff)
{
  start(true);
  cmd = "M,120,120";
  run(200);
  in.ir_raw[0] = 600;  // tape: reported, but no reflex
  run(20);
  EXPECT_EQ(core.irClass(0), scout_fw::IR_LINE);
  EXPECT_TRUE(core.flags() & scout_fw::FLAG_LINE);
  EXPECT_EQ(out.pwm_left, 120);
  in.ir_raw[2] = 1000;  // nothing under the right sensor
  run(10);
  EXPECT_EQ(core.irClass(2), scout_fw::IR_VOID);
  EXPECT_EQ(out.pwm_left, 0);
}

TEST_F(CoreTest, CornerSensorsTriggerTheReflex)
{
  start(false, true);
  cmd = "M,120,120";
  run(200);
  EXPECT_EQ(out.pwm_left, 120);
  in.ir_raw[4] = 1;  // front-right corner module loses the floor
  run(10);
  EXPECT_EQ(core.irClass(4), scout_fw::IR_DARK);
  EXPECT_EQ(out.pwm_left, 0);
  EXPECT_TRUE(core.flags() & scout_fw::FLAG_DROP);
}

TEST_F(CoreTest, AbsentCornerSensorsAreIgnored)
{
  start(false, false);
  in.ir_raw[3] = in.ir_raw[4] = 1;
  cmd = "M,120,120";
  run(200);
  EXPECT_EQ(out.pwm_left, 120);
}

TEST_F(CoreTest, IrReflexCanBeDisabled)
{
  start(false);
  send(frame("C,IRE,0"));
  in.ir_raw[1] = 0;
  cmd = "M,100,100";
  run(300);
  EXPECT_EQ(out.pwm_left, 100);
  EXPECT_TRUE(sawLineStarting("$K,IRE,0"));
}

TEST_F(CoreTest, SonarSweepsAndReportsRange)
{
  start(false);
  send(frame("S,0,30,15"));  // -30, -15, 0, 15, 30 degrees
  std::vector<int> angles;
  for (int k = 0; k < 2000 && angles.size() < 9; ++k) {
    in.now_ms = ++now;
    core.step(in, out);
    in.sonar_echo_us = out.trigger_ping ? 2915 : -1;  // 2915 us = 500 mm
    drain();
    for (const auto & l : lines) {
      int ms, cdeg, mm;
      if (std::sscanf(l.c_str(), "$R,%d,%d,%d", &ms, &cdeg, &mm) == 3) {
        EXPECT_EQ(mm, 499);
        angles.push_back(cdeg / 100);
      }
    }
    lines.clear();
  }
  ASSERT_GE(angles.size(), 9u);
  // the servo heads for the first sweep position, then ping-pongs end to end
  std::vector<int> expected = {-30, -15, 0, 15, 30, 15, 0, -15, -30};
  EXPECT_EQ(std::vector<int>(angles.begin(), angles.begin() + 9), expected);
}

TEST_F(CoreTest, NoEchoReportsZero)
{
  start(false);
  for (int k = 0; k < 500; ++k) {
    in.now_ms = ++now;
    core.step(in, out);
    in.sonar_echo_us = out.trigger_ping ? 0 : -1;
    drain();
  }
  EXPECT_TRUE(sawLineStarting("$R,"));
  for (const auto & l : lines) {
    int ms, cdeg, mm;
    if (std::sscanf(l.c_str(), "$R,%d,%d,%d", &ms, &cdeg, &mm) == 3) {EXPECT_EQ(mm, 0);}
  }
}

TEST_F(CoreTest, CloseSonarBlocksForward)
{
  start(false);
  cmd = "M,100,100";
  for (int k = 0; k < 400; ++k) {
    in.now_ms = ++now;
    if (now % 20 == 0) {send(frame(cmd));}
    core.step(in, out);
    in.sonar_echo_us = out.trigger_ping ? 233 : -1;  // 40 mm, dead ahead
    drain();
  }
  EXPECT_TRUE(core.flags() & scout_fw::FLAG_SONAR_BLOCK);
  EXPECT_EQ(out.pwm_left, 0);
}

TEST_F(CoreTest, EstopLatches)
{
  start(false);
  cmd = "M,100,100";
  run(200);
  send(frame("E,1"));
  run(50);
  EXPECT_EQ(out.pwm_left, 0);
  EXPECT_TRUE(core.flags() & scout_fw::FLAG_ESTOP);
  send(frame("E,0"));
  run(200);
  EXPECT_EQ(out.pwm_left, 100);
}

TEST_F(CoreTest, TelemetryAt50Hz)
{
  start(false);
  run(1000);
  int count = 0;
  for (const auto & l : lines) {
    if (l.rfind("$T,", 0) == 0) {++count;}
  }
  EXPECT_NEAR(count, 50, 1);
}

TEST_F(CoreTest, QueryReturnsHelloAndAllConfig)
{
  start(false);
  send(frame("Q"));
  run(1);
  int k = 0;
  for (const auto & l : lines) {
    if (l.rfind("$K,", 0) == 0) {++k;}
  }
  EXPECT_TRUE(sawLineStarting("$H,"));
  EXPECT_EQ(k, 16);
}

}  // namespace
