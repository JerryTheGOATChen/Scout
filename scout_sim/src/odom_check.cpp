// Odometry check in the simulator: drive a square, compare with the truth.
//
//   ros2 launch scout_bringup robot.launch.py mode:=sim
//   ros2 run scout_sim odom_check
//
// Drives a 1 m square (four straights, four left turns) and a full spin with
// /cmd_vel, then prints how far the laser odometry (odom_laser) and the EKF
// (odometry/filtered) drifted from the simulator's ground truth.
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"

namespace
{

using Pose = std::array<double, 3>;  // x, y, yaw

double mono()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

double deg(double rad) {return rad * 180.0 / M_PI;}

class OdomCheck : public rclcpp::Node
{
public:
  OdomCheck()
  : Node("odom_check")
  {
    side_ = declare_parameter("side", 1.0);
    speed_ = declare_parameter("speed", 0.15);
    turn_rate_ = declare_parameter("turn_rate", 0.8);
    cmd_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    override_ = create_publisher<std_msgs::msg::Float32>("base/ir_override", 10);
    for (const auto & [name, topic] : std::map<std::string, std::string>{
        {"truth", "sim/ground_truth"}, {"laser", "odom_laser"}, {"ekf", "odometry/filtered"}})
    {
      subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
          topic, 10, [this, name = name](nav_msgs::msg::Odometry::ConstSharedPtr m) {
            const auto & q = m->pose.pose.orientation;
            poses_[name] = {m->pose.pose.position.x, m->pose.pose.position.y,
              std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))};
          }));
    }
  }

  void run()
  {
    const double end = mono() + 30.0;
    while (poses_.size() < 3 && mono() < end) {spinOnce();}
    if (poses_.size() < 3) {
      std::string have;
      for (const auto & [name, _] : poses_) {have += " " + name;}
      throw std::runtime_error("missing topics, have:" + have);
    }
    spinFor(3.0);  // settle
    start_ = poses_;
    report("start");
    for (int k = 0; k < 4; ++k) {
      const Pose s = rel("truth");
      driveUntil(speed_, 0.0, [&](const Pose & p) {
          return std::hypot(p[0] - s[0], p[1] - s[1]) >= side_;
        }, 20);
      spinFor(1.0);
      report("side " + std::to_string(k + 1));
      const double target = wrap(M_PI / 2 * (k + 1));
      driveUntil(0.0, turn_rate_, [&](const Pose & p) {
          return std::abs(wrap(p[2] - target)) < 0.03;
        }, 10);
      spinFor(1.0);
      report("turn " + std::to_string(k + 1));
    }
    double turned = 0.0, last = rel("truth")[2];
    driveUntil(0.0, turn_rate_, [&](const Pose & p) {
        turned += wrap(p[2] - last);
        last = p[2];
        return turned >= 2 * M_PI;
      }, 20);
    spinFor(1.5);
    report("after 360 spin");
  }

  void stop() {cmd_->publish(geometry_msgs::msg::Twist());}

private:
  void spinOnce()
  {
    if (!rclcpp::ok()) {throw std::runtime_error("interrupted");}
    rclcpp::spin_some(shared_from_this());
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  // Pose relative to where this estimate started (in its own start frame).
  Pose rel(const std::string & name)
  {
    const Pose & p = poses_.at(name);
    const Pose & p0 = start_.at(name);
    const double c = std::cos(-p0[2]), s = std::sin(-p0[2]);
    const double dx = p[0] - p0[0], dy = p[1] - p0[1];
    return {c * dx - s * dy, s * dx + c * dy, wrap(p[2] - p0[2])};
  }

  void publish(double v, double w)
  {
    geometry_msgs::msg::Twist t;
    t.linear.x = v;
    t.angular.z = w;
    cmd_->publish(t);
    std_msgs::msg::Float32 o;
    o.data = 0.5f;  // it starts on the dock strip
    override_->publish(o);
  }

  void spinFor(double seconds, double v = 0.0, double w = 0.0)
  {
    const double end = mono() + seconds;
    while (mono() < end) {
      publish(v, w);
      spinOnce();
    }
  }

  // Drive until done(truth relative pose) is true.
  void driveUntil(double v, double w, const std::function<bool(const Pose &)> & done,
    double timeout)
  {
    const double end = mono() + timeout;
    while (mono() < end) {
      if (done(rel("truth"))) {return;}
      publish(v, w);
      spinOnce();
    }
  }

  void report(const std::string & label)
  {
    const Pose t = rel("truth");
    std::printf("%14s: truth (%+.3f, %+.3f, %+6.1f deg)", label.c_str(), t[0], t[1], deg(t[2]));
    for (const char * name : {"laser", "ekf"}) {
      const Pose p = rel(name);
      std::printf(" | %s err %5.1f cm %+5.1f deg", name, std::hypot(p[0] - t[0], p[1] - t[1]) *
        100, deg(wrap(p[2] - t[2])));
    }
    std::printf("\n");
    std::fflush(stdout);
  }

  double side_, speed_, turn_rate_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr override_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  std::map<std::string, Pose> poses_, start_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<OdomCheck>();
  int code = 0;
  try {
    node->run();
  } catch (const std::exception & e) {
    std::fprintf(stderr, "odom_check: %s\n", e.what());
    code = 1;
  }
  if (rclcpp::ok()) {node->stop();}
  node.reset();
  rclcpp::shutdown();
  return code;
}
