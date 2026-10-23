// Reacts to the line sensors: classify, record, back away.
//
// The Uno already stopped forward motion within milliseconds of a drop (its
// reflex). This node decides what it was and what to do next:
//
//   CLIFF     analog sensors read VOID while driving         -> hazard + back off
//   TAPE      analog sensors read LINE (the Uno ignores it)  -> stop, hazard + back off
//   BOUNDARY  digital sensors read DARK: cliff or tape       -> hazard + back off
//   LIFTED    all front sensors lost the floor while the car was standing still,
//             or stayed dark for lift_dark_seconds with the wheels not driving
//             forward (or with a jolt, if the robot has an IMU) -> hold still
//                                                                 until put down
//
// Over the dock strip (dock/zone, from the mission manager) dark floor is
// expected: it suspends the Uno's reflex instead (base/ir_override).
//
// Publishes safety/drop_events (DropEvent), cmd_vel_safety (highest twist_mux
// priority), base/ir_override, safety/state (String).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "scout_interfaces/msg/base_state.hpp"
#include "scout_interfaces/msg/drop_event.hpp"
#include "scout_mission/classify.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace scout_mission
{

using scout_interfaces::msg::BaseState;
using scout_interfaces::msg::DropEvent;

namespace
{

double mono()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool pointInPolygon(double x, double y, const std::vector<geometry_msgs::msg::Point32> & pts)
{
  bool inside = false;
  for (size_t i = 0, j = pts.size() - 1; i < pts.size(); j = i++) {
    const double xi = pts[i].x, yi = pts[i].y, xj = pts[j].x, yj = pts[j].y;
    if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) {inside = !inside;}
  }
  return inside;
}

}  // namespace

class SafetySupervisor : public rclcpp::Node
{
public:
  SafetySupervisor()
  : Node("safety_supervisor")
  {
    backoff_speed_ = declare_parameter("backoff_speed", 0.07);
    // Far enough to turn around in place without the chassis corners
    // (~17 cm from the center) sweeping over the band just marked ahead.
    // Measured with odometry: open-loop timing fell ~30% short.
    backoff_distance_ = declare_parameter("backoff_distance", 0.20);
    backoff_timeout_ = declare_parameter("backoff_timeout", 6.0);
    event_holdoff_ = declare_parameter("event_holdoff", 1.0);
    lift_accel_ = declare_parameter("lift_accel_threshold", 2.5);
    put_down_s_ = declare_parameter("put_down_seconds", 2.0);
    lift_dark_s_ = declare_parameter("lift_dark_seconds", 2.0);
    map_frame_ = declare_parameter("map_frame", "map");
    base_frame_ = declare_parameter("base_frame", "base_footprint");

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    const auto latched = rclcpp::QoS(1).transient_local();
    event_pub_ = create_publisher<DropEvent>("safety/drop_events", 10);
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_safety", 10);
    override_pub_ = create_publisher<std_msgs::msg::Float32>("base/ir_override", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("safety/state", latched);
    state_sub_ = create_subscription<BaseState>(
      "base/state", 20, [this](BaseState::ConstSharedPtr m) {onState(*m);});
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu/data", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        const auto & a = m->linear_acceleration;
        const double mag = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
        jolt_.emplace_back(mono(), std::abs(mag - 9.81));
        if (jolt_.size() > 60) {jolt_.pop_front();}
      });
    dock_sub_ = create_subscription<geometry_msgs::msg::PolygonStamped>(
      "dock/zone", latched, [this](geometry_msgs::msg::PolygonStamped::ConstSharedPtr m) {
        dock_zone_ = *m;
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odometry/filtered", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        odom_xy_ = std::make_pair(m->pose.pose.position.x, m->pose.pose.position.y);
      });
    setState("ok");
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {tick();});
  }

private:
  void setState(const std::string & s)
  {
    if (s == state_) {return;}
    state_ = s;
    std_msgs::msg::String m;
    m.data = s;
    state_pub_->publish(m);
    if (s != "ok") {RCLCPP_INFO(get_logger(), "safety: %s", s.c_str());}
  }

  bool inDockZone()
  {
    if (!dock_zone_ || dock_zone_->polygon.points.size() < 3) {return false;}
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return false;
    }
    // check the line sensors' area, ~10 cm ahead of the base
    const auto & q = t.transform.rotation;
    const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    const double x = t.transform.translation.x + 0.10 * std::cos(yaw);
    const double y = t.transform.translation.y + 0.10 * std::sin(yaw);
    return pointInPolygon(x, y, dock_zone_->polygon.points);
  }

  void onState(const BaseState & s)
  {
    const double now = mono();
    const int n = s.corner_sensors ? 5 : 3;
    std::array<uint8_t, 5> cls;
    std::copy(s.ir_class.begin(), s.ir_class.end(), cls.begin());
    history_.push_back(s);
    if (history_.size() > 25) {history_.pop_front();}  // ~0.5 s of BaseState
    if (!prev_) {  // first sample: nothing to compare with yet
      const auto c = classify(cls, n, std::vector<bool>(n, false), {}, false, false);
      prev_ = std::make_pair(c.drop, c.line);
      return;
    }
    const bool driving = drivingForward();
    const bool was_dark = mainDark(prev_->first);
    const auto c = classify(cls, n, prev_->first, prev_->second, driving, recentJolt(now));
    prev_ = std::make_pair(c.drop, c.line);

    if (lifted_) {
      waitForPutDown(std::any_of(c.drop.begin(), c.drop.end(), [](bool d) {return d;}), now);
      return;
    }
    if (darkTooLong(mainDark(c.drop), was_dark, driving, now)) {
      RCLCPP_WARN(get_logger(), "all line sensors dark for %.1f s with the wheels stopped:"
        " treating the robot as lifted", lift_dark_s_);
      report(s.header.stamp, DropEvent::LIFTED, {true, true, true, false, false}, now);
      return;
    }
    if (!c.kind) {return;}
    if (inDockZone()) {
      // the dock strip is supposed to be dark: let the Uno drive over it
      std_msgs::msg::Float32 o;
      o.data = 1.5f;
      override_pub_->publish(o);
      setState("dock_crossing");
      return;
    }
    if (now - last_event_ < event_holdoff_) {return;}
    report(s.header.stamp, *c.kind, c.sensors, now);
  }

  static bool mainDark(const std::vector<bool> & drop) {return drop[0] && drop[1] && drop[2];}

  // forward PWM in the samples just before the newest one
  bool drivingForward() const
  {
    const size_t first = history_.size() > 15 ? history_.size() - 15 : 0;
    for (size_t i = first; i + 1 < history_.size(); ++i) {
      if (history_[i].pwm_left > 0 || history_[i].pwm_right > 0) {return true;}
    }
    return false;
  }

  // only with an IMU, which the stock car doesn't have
  bool recentJolt(double now) const
  {
    return std::any_of(jolt_.begin(), jolt_.end(), [&](const auto & j) {
               return now - j.first < 0.6 && j.second > lift_accel_;
             });
  }

  // Lifted: hold until every sensor has seen floor for put_down_seconds.
  void waitForPutDown(bool any_drop, double now)
  {
    if (any_drop) {
      floor_since_.reset();
    } else if (!floor_since_) {
      floor_since_ = now;
    } else if (now - *floor_since_ > put_down_s_) {
      lifted_ = false;
      RCLCPP_INFO(get_logger(), "back on the floor");
    }
  }

  // No IMU to feel a pick-up: the three main sensors going dark from floor
  // and staying dark while the wheels aren't driving forward means the car is
  // off the ground (or wedged at an edge, where holding still is right too).
  bool darkTooLong(bool dark, bool was_dark, bool driving, double now)
  {
    if (dark && !was_dark && !inDockZone()) {
      dark_since_ = now;
    } else if (!dark) {
      dark_since_.reset();
    }
    if (dark_since_ && !driving && now - *dark_since_ > lift_dark_s_) {
      dark_since_.reset();
      return true;
    }
    return false;
  }

  // Publish a drop event and start what it calls for: hold still when lifted,
  // otherwise back away from the edge.
  void report(const builtin_interfaces::msg::Time & stamp, uint8_t kind,
    const std::array<bool, 5> & sensors, double now)
  {
    last_event_ = now;
    DropEvent ev;
    ev.header.stamp = stamp;
    ev.header.frame_id = base_frame_;
    ev.kind = kind;
    std::string which;
    for (int i = 0; i < 5; ++i) {
      ev.sensors[i] = sensors[i];
      if (sensors[i]) {which += (which.empty() ? "" : ", ") + std::to_string(i);}
    }
    event_pub_->publish(ev);
    static const char * names[] = {"drop-off", "tape", "drop-off or tape", "lifted"};
    RCLCPP_WARN(get_logger(), "%s under sensors [%s]", names[kind & 3], which.c_str());
    if (kind == DropEvent::LIFTED) {
      lifted_ = true;
      floor_since_.reset();
      backoff_until_ = 0.0;
    } else {
      backoff_until_ = now + backoff_timeout_;
      backoff_from_ = odom_xy_;
    }
  }

  bool backedOffEnough()
  {
    if (!backoff_from_ || !odom_xy_) {return false;}  // no odometry: back off for the whole timeout
    const double d = std::hypot(odom_xy_->first - backoff_from_->first,
        odom_xy_->second - backoff_from_->second);
    if (d >= backoff_distance_) {
      backoff_until_ = 0.0;
      return true;
    }
    return false;
  }

  void tick()
  {
    const double now = mono();
    if (lifted_) {
      cmd_pub_->publish(geometry_msgs::msg::Twist());  // hold still (overrides everything)
      setState("lifted");
    } else if (now < backoff_until_ && !backedOffEnough()) {
      geometry_msgs::msg::Twist t;
      t.linear.x = -backoff_speed_;
      cmd_pub_->publish(t);
      setState("backing_off");
    } else if (state_ == "dock_crossing" && prev_ &&
      (prev_->first[0] || prev_->first[1] || prev_->first[2]))
    {
      std_msgs::msg::Float32 o;
      o.data = 1.0f;
      override_pub_->publish(o);
    } else {
      setState("ok");
    }
  }

  double backoff_speed_, backoff_distance_, backoff_timeout_, event_holdoff_;
  double lift_accel_, put_down_s_, lift_dark_s_;
  std::string map_frame_, base_frame_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<DropEvent>::SharedPtr event_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr override_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Subscription<BaseState>::SharedPtr state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr dock_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::optional<std::pair<std::vector<bool>, std::array<bool, 3>>> prev_;  // drop, line
  std::deque<BaseState> history_;
  std::deque<std::pair<double, double>> jolt_;  // (time, |a| - g)
  std::optional<geometry_msgs::msg::PolygonStamped> dock_zone_;
  double last_event_ = 0.0;
  double backoff_until_ = 0.0;
  std::optional<std::pair<double, double>> backoff_from_, odom_xy_;
  bool lifted_ = false;
  std::optional<double> floor_since_;
  std::optional<double> dark_since_;  // the main sensors went dark (lift detection)
  std::string state_;
};

}  // namespace scout_mission

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scout_mission::SafetySupervisor>());
  rclcpp::shutdown();
  return 0;
}
