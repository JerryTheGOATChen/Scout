// Measures the motor model that base_bridge uses (the car has no encoders).
//
// Needs about 1.5 m of clear floor in front of AND behind the car, with the
// lidar odometry running (robot.launch.py). It drives forward and back at
// several PWM levels, then spins both ways, and measures the actual motion with
// the lidar odometry (speed and turn rate; the car has no gyro). It fits, per side,
// speed = gain * (pwm - deadband), plus the effective track width for turning.
//
//   ros2 launch scout_bringup robot.launch.py
//   ros2 run scout_base motor_calibration
#include <csignal>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"

namespace
{

std::atomic<bool> g_abort{false};

void onSignal(int) {g_abort = true;}

struct Aborted {};

double mono()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string expandUser(const std::string & path)
{
  const char * home = std::getenv("HOME");
  if (!path.empty() && path[0] == '~' && home) {return home + path.substr(1);}
  return path;
}

// Least squares y = a x + b.
std::pair<double, double> fitLine(const std::vector<std::pair<double, double>> & pts)
{
  const double n = static_cast<double>(pts.size());
  double mx = 0.0, my = 0.0;
  for (const auto & [x, y] : pts) {
    mx += x / n;
    my += y / n;
  }
  double sxx = 0.0, sxy = 0.0;
  for (const auto & [x, y] : pts) {
    sxx += (x - mx) * (x - mx);
    sxy += (x - mx) * (y - my);
  }
  if (pts.empty() || sxx < 1e-9) {
    throw std::runtime_error("need at least two different PWM levels that moved the car");
  }
  const double a = sxy / sxx;
  return {a, my - a * mx};
}

class MotorCalibration : public rclcpp::Node
{
public:
  MotorCalibration()
  : Node("motor_calibration")
  {
    levels_ = declare_parameter<std::vector<int64_t>>("levels", {100, 130, 160, 200, 240});
    segment_ = declare_parameter("segment_seconds", 1.6);
    settle_ = declare_parameter("settle_seconds", 0.6);
    geom_track_ = declare_parameter("geometric_track", 0.14);
    out_ = expandUser(declare_parameter("output", "~/scout_motor_model.yaml"));
    pub_ = create_publisher<std_msgs::msg::Int16MultiArray>("base/raw_pwm", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom_laser", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        vx_ = m->twist.twist.linear.x;
        wz_ = m->twist.twist.angular.z;
      });
  }

  void run()
  {
    const double t0 = mono();
    while ((!vx_ || !wz_) && mono() - t0 < 10.0) {spinOnce(0.1);}
    if (!vx_ || !wz_) {
      throw std::runtime_error("no odom_laser: start robot.launch.py first");
    }
    std::cout << "Make sure there is 1.5 m of clear floor in front of and behind the car.\n"
              << "Press Enter to start (Ctrl-C aborts and stops the motors)..." << std::flush;
    std::string line;
    if (!std::getline(std::cin, line) || g_abort) {throw Aborted{};}

    std::vector<std::pair<double, double>> left_pts, right_pts, spins;
    for (const int64_t level : levels_) {
      const int p = static_cast<int>(level);
      for (const int sign : {1, -1}) {
        const auto [v, w] = spinFor(segment_, sign * p, sign * p, true);
        stop();
        const double vl = v - 0.5 * geom_track_ * w;
        const double vr = v + 0.5 * geom_track_ * w;
        left_pts.emplace_back(p, sign * vl);
        right_pts.emplace_back(p, sign * vr);
        std::printf("pwm %+4d: v %+.3f m/s, w %+.3f rad/s\n", sign * p, v, w);
      }
      for (const int sign : {1, -1}) {
        const double w = spinFor(segment_, -sign * p, sign * p, true).second;
        stop();
        spins.emplace_back(p, sign * w);
        std::printf("spin pwm %d: w %+.3f rad/s\n", p, sign * w);
      }
      std::fflush(stdout);
    }

    auto side = [](const std::vector<std::pair<double, double>> & points) {
        std::vector<std::pair<double, double>> moved;
        for (const auto & pt : points) {
          if (pt.second > 0.02) {moved.push_back(pt);}
        }
        const auto [a, b] = fitLine(moved);
        return std::make_pair(-b / a, a);  // deadband, gain
      };
    const auto [dl, gl] = side(left_pts);
    const auto [dr, gr] = side(right_pts);
    std::vector<double> widths;
    std::vector<std::pair<double, double>> turn_pts;
    for (const auto & [p, w] : spins) {
      if (w > 0.2) {
        const double vl = gl * std::max(0.0, p - dl);
        const double vr = gr * std::max(0.0, p - dr);
        widths.push_back((vl + vr) / w);
        turn_pts.emplace_back(p, w);
      }
    }
    double track = geom_track_ * 1.6;
    if (!widths.empty()) {
      track = 0.0;
      for (double w : widths) {track += w / widths.size();}
    }
    double boost = 0.0;
    if (turn_pts.size() >= 2) {
      const auto [a, b] = fitLine(turn_pts);
      boost = std::max(0.0, -b / a - 0.5 * (dl + dr));
    }
    char when[32];
    const std::time_t t = std::time(nullptr);
    std::strftime(when, sizeof(when), "%Y-%m-%d %H:%M", std::localtime(&t));
    char text[512];
    std::snprintf(text, sizeof(text),
      "# measured by motor_calibration on %s\n"
      "left_deadband: %.1f\nleft_gain: %.6f\n"
      "right_deadband: %.1f\nright_gain: %.6f\n"
      "track_width: %.3f\nturn_boost_pwm: %.1f\n",
      when, dl, gl, dr, gr, track, boost);
    std::ofstream(out_) << text;
    std::printf("\n%s\nwritten to %s; copy these into scout_bringup/config/hardware.yaml under"
      " base_bridge (top speed at PWM 255: %.2f m/s)\n", text, out_.c_str(),
      std::min(gl * (255 - dl), gr * (255 - dr)));
  }

  void stopMotors()
  {
    std_msgs::msg::Int16MultiArray zero;
    zero.data = {0, 0};
    for (int i = 0; i < 5; ++i) {
      pub_->publish(zero);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }

private:
  void spinOnce(double seconds)
  {
    if (g_abort) {throw Aborted{};}
    rclcpp::spin_some(shared_from_this());
    std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
  }

  // Drives at raw PWM; returns the mean (v, w) after the settle time.
  std::pair<double, double> spinFor(double seconds, int left, int right, bool record)
  {
    std::vector<double> vs, ws;
    std_msgs::msg::Int16MultiArray cmd;
    cmd.data = {static_cast<int16_t>(left), static_cast<int16_t>(right)};
    const double start = mono();
    while (mono() - start < seconds) {
      pub_->publish(cmd);
      spinOnce(0.02);
      if (record && mono() - start > settle_) {
        if (vx_) {vs.push_back(*vx_);}
        if (wz_) {ws.push_back(*wz_);}
      }
    }
    auto mean = [](const std::vector<double> & v) {
        double s = 0.0;
        for (double x : v) {s += x;}
        return v.empty() ? 0.0 : s / v.size();
      };
    return {mean(vs), mean(ws)};
  }

  void stop() {spinFor(0.7, 0, 0, false);}

  std::vector<int64_t> levels_;
  double segment_, settle_, geom_track_;
  std::string out_;
  std::optional<double> vx_, wz_;
  rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

}  // namespace

int main(int argc, char ** argv)
{
  // Our own Ctrl-C handler: the motors must get a stop command before ROS shuts down.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  struct sigaction sa {};
  sa.sa_handler = onSignal;
  sigemptyset(&sa.sa_mask);
  sigaction(SIGINT, &sa, nullptr);  // no SA_RESTART: a blocked read returns
  sigaction(SIGTERM, &sa, nullptr);
  int code = 0;
  auto node = std::make_shared<MotorCalibration>();
  try {
    node->run();
  } catch (const Aborted &) {
    std::printf("\naborted\n");
  } catch (const std::exception & e) {
    std::fprintf(stderr, "\nmotor_calibration: %s\n", e.what());
    code = 1;
  }
  node->stopMotors();
  node.reset();
  rclcpp::shutdown();
  return code;
}
