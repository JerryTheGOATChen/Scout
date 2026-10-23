// The whole mission, start to finish:
//
//   WAITING    SLAM, Nav2 and the Uno are up; remember where home is
//   UNDOCKING  if the car starts on its tape strip: roll off it
//   EXPLORING  the frontier explorer runs until nothing reachable is left
//              (or time / battery runs out)
//   RETURNING  Nav2 back home (to just behind the strip, if there is one)
//   DOCKING    follow the strip with the line sensors and stop at its end:
//              the car is now physically back where it started (within ~2 cm),
//              so wherever SLAM thinks it is, the difference is SLAM's drift
//   SAVING     map, pose graph, hazards, a picture and a report
//   DONE
//
// Output: ~/scout_maps/<date_time>/ with map.pgm/.yaml, posegraph, hazards.yaml,
// mission_map.png, mission_report.yaml.
//
// The mission is one long procedure, so it runs on the main thread (run())
// while a multi-threaded executor delivers messages and service replies in
// the background; mutex_ guards what both sides touch.
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include "geometry_msgs/msg/point32.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "scout_interfaces/msg/base_state.hpp"
#include "scout_interfaces/msg/explorer_status.hpp"
#include "scout_interfaces/msg/mission_status.hpp"
#include "scout_interfaces/srv/save_to.hpp"
#include "scout_mission/png.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "slam_toolbox/srv/serialize_pose_graph.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace scout_mission
{

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using scout_interfaces::msg::BaseState;
using scout_interfaces::msg::ExplorerStatus;
using scout_interfaces::msg::MissionStatus;
using Trigger = std_srvs::srv::Trigger;

namespace
{

// rclcpp shut down (Ctrl-C) while the mission was running
struct Shutdown {};

double mono()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

std::string expandUser(const std::string & path)
{
  const char * home = std::getenv("HOME");
  if (!path.empty() && path[0] == '~' && home) {return home + path.substr(1);}
  return path;
}

// A number for the report, rounded: "0.123", "12.0".
YAML::Node num(double v, int digits)
{
  char b[48];
  std::snprintf(b, sizeof(b), "%.*f", digits, v);
  std::string s = b;
  if (s.find('.') != std::string::npos) {
    while (s.back() == '0') {s.pop_back();}
    if (s.back() == '.') {s += '0';}
  }
  if (s == "-0.0") {s = "0.0";}
  return YAML::Node(s);
}

std::string dump(const YAML::Node & n)
{
  YAML::Emitter e;
  e << n;
  return std::string(e.c_str()) + "\n";
}

struct Pose
{
  double x, y, yaw;
};

struct Hazard
{
  double x, y;
  int type;
};

}  // namespace

class MissionManager : public rclcpp::Node
{
public:
  MissionManager()
  : Node("mission_manager")
  {
    start_delay_ = declare_parameter("start_delay", 3.0);
    explore_timeout_ = declare_parameter("explore_timeout", 1200.0);
    return_home_ = declare_parameter("return_home", true);
    dock_mode_ = declare_parameter("dock", "auto");  // auto | true | false
    save_dir_ = expandUser(declare_parameter("save_dir", "~/scout_maps"));
    dock_length_ = declare_parameter("dock_strip_length", 0.55);
    predock_ = declare_parameter("predock_distance", 0.40);
    dock_speed_ = declare_parameter("dock_speed", 0.05);
    line_gain_ = declare_parameter("line_gain", 0.9);
    sensor_x_ = declare_parameter("line_sensor_x", 0.10);
    map_frame_ = declare_parameter("map_frame", "map");
    base_frame_ = declare_parameter("base_frame", "base_footprint");

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    const auto latched = rclcpp::QoS(1).transient_local();
    status_pub_ = create_publisher<MissionStatus>("mission/status", latched);
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_behavior", 10);
    override_pub_ = create_publisher<std_msgs::msg::Float32>("base/ir_override", 10);
    dock_pub_ = create_publisher<geometry_msgs::msg::PolygonStamped>("dock/zone", latched);
    checker_pub_ = create_publisher<std_msgs::msg::String>("goal_checker_selector", latched);
    nav_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    explore_start_ = create_client<Trigger>("explorer/start");
    explore_stop_ = create_client<Trigger>("explorer/stop");
    serialize_cli_ = create_client<slam_toolbox::srv::SerializePoseGraph>(
      "slam_toolbox/serialize_map");
    save_hazards_cli_ = create_client<scout_interfaces::srv::SaveTo>("hazard_mapper/save");

    base_sub_ = create_subscription<BaseState>(
      "base/state", 10, [this](BaseState::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        base_ = m;
      });
    explorer_sub_ = create_subscription<ExplorerStatus>(
      "explore/status", latched, [this](ExplorerStatus::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        explorer_ = m;
      });
    safety_sub_ = create_subscription<std_msgs::msg::String>(
      "safety/state", latched, [this](std_msgs::msg::String::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        safety_ = m->data;
      });
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      "map", latched, [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        grid_ = m;
      });
    hazard_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "hazards/cloud", latched, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
        onHazards(*m);
      });

    t0_ = mono();
    status_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {
          publishStatus();
        });
    path_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {recordPath();});
  }

  void run()
  {
    setState("WAITING", "waiting for SLAM, Nav2 and the Uno");
    const bool ok =
      waitFor([this]() {return lockedBase() != nullptr;}, 60, "base/state") &&
      waitFor([this]() {return pose().has_value();}, 60, "map -> base TF") &&
      nav_->wait_for_action_server(std::chrono::seconds(60)) &&
      explore_start_->wait_for_service(std::chrono::seconds(60));
    if (!ok) {
      setState("FAILED", "the system did not come up");
      return;
    }
    pause(start_delay_);
    home_ = pose();
    report_["home"].push_back(num(home_->x, 3));
    report_["home"].push_back(num(home_->y, 3));
    report_["home"].push_back(num(home_->yaw, 3));

    const auto on_line = mainSensorsOnLine();
    const bool any_on = on_line[0] || on_line[1] || on_line[2];
    docked_ = dock_mode_ == "true" || (dock_mode_ == "auto" && any_on);
    report_["dock"] = docked_;
    if (docked_) {
      publishDockZone();
      undock();
    }

    explore();
    if (return_home_) {
      goHome();
      if (docked_) {dock();}
    }
    save();
    setState("DONE", "saved to " + (report_["saved_to"] ? report_["saved_to"].as<std::string>() :
      std::string("?")));
  }

  void drive(double v, double w)
  {
    geometry_msgs::msg::Twist t;
    t.linear.x = v;
    t.angular.z = w;
    cmd_pub_->publish(t);
  }

private:
  // ---------------------------------------------------------------- inputs

  void onHazards(const sensor_msgs::msg::PointCloud2 & m)
  {
    std::vector<Hazard> hz;
    if (m.width * m.height > 0) {
      sensor_msgs::PointCloud2ConstIterator<float> ix(m, "x"), iy(m, "y"), it(m, "type");
      for (; ix != ix.end(); ++ix, ++iy, ++it) {
        if (std::isnan(*ix) || std::isnan(*iy) || std::isnan(*it)) {continue;}
        hz.push_back({*ix, *iy, static_cast<int>(*it)});
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    hazards_ = std::move(hz);
  }

  BaseState::ConstSharedPtr lockedBase()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return base_;
  }

  ExplorerStatus::ConstSharedPtr lockedExplorer()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return explorer_;
  }

  std::string lockedSafety()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return safety_;
  }

  std::optional<Pose> pose()
  {
    try {
      const auto t = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
      const auto & q = t.transform.rotation;
      const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
      return Pose{t.transform.translation.x, t.transform.translation.y, yaw};
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  void recordPath()
  {
    const auto p = pose();
    if (!p) {return;}
    std::lock_guard<std::mutex> lock(mutex_);
    if (!path_.empty()) {distance_ += std::hypot(p->x - path_.back().x, p->y - path_.back().y);}
    path_.push_back(*p);
  }

  void publishStatus()
  {
    MissionStatus m;
    m.header.stamp = now();
    std::lock_guard<std::mutex> lock(mutex_);
    m.state = state_;
    m.detail = detail_;
    m.elapsed_s = static_cast<float>(mono() - t0_);
    m.known_area_m2 = explorer_ ? explorer_->known_area_m2 : 0.0f;
    m.hazards = static_cast<uint32_t>(hazards_.size());
    m.distance_m = static_cast<float>(distance_);
    status_pub_->publish(m);
  }

  void setState(const std::string & state, const std::string & detail = "")
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      state_ = state;
      detail_ = detail;
    }
    RCLCPP_INFO(get_logger(), "[%s] %s", state.c_str(), detail.c_str());
    publishStatus();
  }

  void setDetail(const std::string & detail)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    detail_ = detail;
  }

  // ---------------------------------------------------------------- helpers

  void pause(double seconds)
  {
    if (!rclcpp::ok()) {throw Shutdown{};}
    std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
    if (!rclcpp::ok()) {throw Shutdown{};}
  }

  bool waitFor(const std::function<bool()> & cond, double timeout, const std::string & what)
  {
    const double end = mono() + timeout;
    while (mono() < end) {
      if (cond()) {return true;}
      pause(0.1);
    }
    RCLCPP_WARN(get_logger(), "timed out waiting for %s", what.c_str());
    return false;
  }

  template<typename SrvT>
  typename SrvT::Response::SharedPtr call(
    const typename rclcpp::Client<SrvT>::SharedPtr & client,
    const typename SrvT::Request::SharedPtr & request, double timeout = 10.0)
  {
    const auto wait = std::chrono::duration<double>(timeout);
    if (!client->wait_for_service(wait)) {
      RCLCPP_ERROR(get_logger(), "service %s not available", client->get_service_name());
      return nullptr;
    }
    auto fut = client->async_send_request(request);
    if (fut.wait_for(wait) != std::future_status::ready) {
      client->remove_pending_request(fut);
      return nullptr;
    }
    return fut.get();
  }

  void trigger(const rclcpp::Client<Trigger>::SharedPtr & client)
  {
    call<Trigger>(client, std::make_shared<Trigger::Request>());
  }

  void irOverride(double seconds)
  {
    std_msgs::msg::Float32 m;
    m.data = static_cast<float>(seconds);
    override_pub_->publish(m);
  }

  std::array<bool, 3> mainSensorsOnLine()
  {
    const auto b = lockedBase();
    std::array<bool, 3> on{false, false, false};
    if (!b) {return on;}
    for (int i = 0; i < 3; ++i) {
      on[i] = b->ir_class[i] == BaseState::IR_LINE || b->ir_class[i] == BaseState::IR_DARK;
    }
    return on;
  }

  bool anyOnLine()
  {
    const auto on = mainSensorsOnLine();
    return on[0] || on[1] || on[2];
  }

  bool navigate(double x, double y, double yaw, bool precise = false, double timeout = 180.0,
    int attempts = 3)
  {
    std_msgs::msg::String sel;
    sel.data = precise ? "precise_goal_checker" : "general_goal_checker";
    checker_pub_->publish(sel);
    for (int attempt = 0; attempt < attempts; ++attempt) {
      if (!nav_->wait_for_action_server(std::chrono::seconds(10))) {return false;}
      NavigateToPose::Goal goal;
      goal.pose.header.frame_id = map_frame_;
      goal.pose.header.stamp = now();
      goal.pose.pose.position.x = x;
      goal.pose.pose.position.y = y;
      goal.pose.pose.orientation.z = std::sin(yaw / 2);
      goal.pose.pose.orientation.w = std::cos(yaw / 2);
      rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
      // ask for the result as soon as the goal is accepted
      options.result_callback = [](const auto &) {};
      auto handle_fut = nav_->async_send_goal(goal, options);
      if (!waitFor([&]() {
          return handle_fut.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
        }, 10.0, "goal acceptance"))
      {
        continue;
      }
      const auto handle = handle_fut.get();
      if (!handle) {continue;}  // rejected
      auto result_fut = nav_->async_get_result(handle);
      if (waitFor([&]() {
          return result_fut.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
        }, timeout, "navigation result"))
      {
        if (result_fut.get().code == rclcpp_action::ResultCode::SUCCEEDED) {return true;}
      } else {
        nav_->async_cancel_goal(handle);
      }
      RCLCPP_WARN(get_logger(), "navigation attempt %d failed", attempt + 1);
      if (attempt + 1 < attempts) {unstick();}
    }
    return false;
  }

  // Back up a little along the way we came (known floor), then pause.
  //
  // If the footprint touches a lethal cell (a hazard just marked at the
  // nose, a person who walked past), every move Nav2 considers starts in
  // collision, recoveries included. Backing straight out clears it.
  void unstick(double distance = 0.12, double speed = 0.06)
  {
    const auto start = pose();
    const double end = mono() + distance / speed + 1.0;
    while (mono() < end) {
      const auto p = pose();
      if (start && p && std::hypot(p->x - start->x, p->y - start->y) >= distance) {break;}
      drive(-speed, 0.0);
      pause(0.05);
    }
    drive(0.0, 0.0);
    pause(2.0);  // let the costmaps catch up
  }

  // ---------------------------------------------------------------- phases

  void publishDockZone()
  {
    const double c = std::cos(home_->yaw), s = std::sin(home_->yaw);
    // the strip runs from the line sensors back under the car
    const double x_front = sensor_x_ + 0.15;
    const double x_back = sensor_x_ - dock_length_ - 0.15;
    const double half_w = 0.12;
    geometry_msgs::msg::PolygonStamped poly;
    poly.header.frame_id = map_frame_;
    poly.header.stamp = now();
    const double corners[4][2] = {{x_front, half_w}, {x_back, half_w}, {x_back, -half_w},
      {x_front, -half_w}};
    for (const auto & [lx, ly] : corners) {
      geometry_msgs::msg::Point32 p;
      p.x = static_cast<float>(home_->x + c * lx - s * ly);
      p.y = static_cast<float>(home_->y + s * lx + c * ly);
      poly.polygon.points.push_back(p);
    }
    dock_pub_->publish(poly);
  }

  void undock()
  {
    setState("UNDOCKING", "rolling off the dock strip");
    const auto start = pose();
    const double end = mono() + 6.0;
    std::optional<double> off_since;
    while (mono() < end) {
      irOverride(0.5);
      drive(0.06, 0.0);
      const auto p = pose();
      const double moved = (p && start) ? std::hypot(p->x - start->x, p->y - start->y) : 0.0;
      if (!anyOnLine()) {
        if (!off_since) {off_since = moved;}
        if (moved - *off_since > 0.10) {break;}
      }
      pause(0.05);
    }
    drive(0.0, 0.0);
  }

  void explore()
  {
    setState("EXPLORING", "frontier exploration");
    trigger(explore_start_);
    const double t_start = mono();
    bool paused = false;
    while (true) {
      pause(0.5);
      const std::string safety = lockedSafety();
      if (safety == "lifted" && !paused) {
        paused = true;
        trigger(explore_stop_);
        setState("PAUSED", "robot lifted; put it back down to continue");
        continue;
      }
      if (paused) {
        if (safety != "lifted") {
          paused = false;
          setState("EXPLORING", "resumed (if the robot was moved, SLAM may need a moment to"
            " relocalize)");
          trigger(explore_start_);
        }
        continue;
      }
      const auto e = lockedExplorer();
      if (mono() - t_start > 60.0 && (!e || (e->known_area_m2 <= 0.0 && e->goals_sent == 0))) {
        report_["explore_end"] = "no costmap after 60 s (did Nav2 come up?)";
        RCLCPP_ERROR(get_logger(), "the explorer has no costmap after 60 s: check the Nav2"
          " lifecycle messages in the log (a TF problem usually)");
        break;
      }
      if (e && e->state == ExplorerStatus::DONE) {
        report_["explore_end"] = "no frontiers left";
        break;
      }
      if (e && e->state == ExplorerStatus::FAILED) {
        report_["explore_end"] = "explorer failed";
        break;
      }
      if (mono() - t_start > explore_timeout_) {
        report_["explore_end"] = "time limit";
        break;
      }
      const auto b = lockedBase();
      if (b && (b->flags & BaseState::FLAG_LOW_BATT)) {
        report_["explore_end"] = "low battery";
        break;
      }
      if (e) {
        char d[96];
        std::snprintf(d, sizeof(d), "%u frontiers, %.1f m2 known", e->frontiers,
          e->known_area_m2);
        setDetail(d);
      } else {
        setDetail("starting");
      }
    }
    trigger(explore_stop_);
    report_["explore_seconds"] = num(mono() - t_start, 1);
    if (const auto e = lockedExplorer()) {
      report_["known_area_m2"] = num(e->known_area_m2, 2);
      report_["goals_sent"] = e->goals_sent;
      report_["goals_failed"] = e->goals_failed;
    }
  }

  void goHome()
  {
    bool ok;
    if (docked_) {
      const double gx = home_->x - predock_ * std::cos(home_->yaw);
      const double gy = home_->y - predock_ * std::sin(home_->yaw);
      setState("RETURNING", "to the dock approach point");
      ok = navigate(gx, gy, home_->yaw, true);
    } else {
      setState("RETURNING", "to the start");
      ok = navigate(home_->x, home_->y, home_->yaw);
    }
    report_["returned"] = ok;
    if (!ok) {docked_ = false;}  // can't dock if we're not near it
  }

  void dock()
  {
    setState("DOCKING", "looking for the strip");
    if (!findLine()) {
      report_["docked"] = false;
      setState("DOCKING", "strip not found; staying here");
      return;
    }
    setState("DOCKING", "following the strip");
    // Steer by the line alone: the strip defines the heading. (Holding
    // SLAM's idea of the home heading fought the line when SLAM's yaw was
    // off, and the car slid off the strip's side.)
    std::optional<Pose> start;
    while (!(start = pose())) {pause(0.02);}
    double last_override = 0.0;
    std::optional<double> on_dist, lost_since;
    std::array<std::optional<double>, 3> off_at;  // distance at which each sensor last left
    double last_side = 0.0;
    bool ok = false;
    while (true) {
      const double t = mono();
      if (t - last_override > 0.4) {
        irOverride(1.0);
        last_override = t;
      }
      const auto p = pose();
      if (!p) {
        pause(0.02);
        continue;
      }
      const double travelled = std::hypot(p->x - start->x, p->y - start->y);
      const auto lm = mainSensorsOnLine();
      for (int i = 0; i < 3; ++i) {
        if (lm[i]) {
          off_at[i].reset();
        } else if (!off_at[i]) {
          off_at[i] = travelled;
        }
      }
      double w;
      if (lm[0] || lm[1] || lm[2]) {
        if (!on_dist) {on_dist = travelled;}
        lost_since.reset();
        const double err = (lm[0] ? 1.0 : 0.0) - (lm[2] ? 1.0 : 0.0);
        if (err != 0.0) {last_side = err;}
        w = line_gain_ * err;
      } else {
        const double off_max = std::max({*off_at[0], *off_at[1], *off_at[2]});
        const double off_min = std::min({*off_at[0], *off_at[1], *off_at[2]});
        if (on_dist && travelled - *on_dist > 0.08 && off_max - off_min < 0.02) {
          ok = true;  // all three left together: the end of the strip
          break;
        }
        // slid off a side: turn back toward where the strip was
        if (!lost_since) {lost_since = travelled;}
        if (travelled - *lost_since > 0.10) {break;}
        w = 0.8 * last_side;
      }
      if (travelled > predock_ + 0.35) {break;}
      drive(dock_speed_, std::clamp(w, -0.6, 0.6));
      pause(0.02);
    }
    drive(0.0, 0.0);
    pause(1.0);
    const auto end = pose();
    report_["docked"] = ok;
    if (ok && end) {
      // in the home frame: physically ~0 (the strip ends 1 cm past the start position)
      const double c = std::cos(-home_->yaw), s = std::sin(-home_->yaw);
      const double dx = end->x - home_->x, dy = end->y - home_->y;
      const double fwd = c * dx - s * dy, side = s * dx + c * dy;
      const double dist = std::hypot(fwd - 0.01, side);
      const double heading = wrap(end->yaw - home_->yaw) * 180.0 / M_PI;
      YAML::Node drift;
      drift["along_m"] = num(fwd - 0.01, 3);
      drift["sideways_m"] = num(side, 3);
      drift["distance_m"] = num(dist, 3);
      drift["heading_deg"] = num(heading, 2);
      drift["note"] = "the robot is physically back at its start (+-2 cm); this is how far"
        " SLAM thinks it is from there";
      report_["slam_drift"] = drift;
      char d[96];
      std::snprintf(d, sizeof(d), "docked; SLAM drift %.1f cm, %.1f deg", 100 * dist, heading);
      setState("DOCKING", d);
    }
  }

  bool findLine()
  {
    if (anyOnLine()) {return true;}
    const auto start = pose();
    // creep forward a little, then sweep the nose left and right
    while (start) {
      const auto p = pose();
      if (!p || std::hypot(p->x - start->x, p->y - start->y) >= 0.15) {break;}
      irOverride(0.5);
      drive(0.04, 0.0);
      pause(0.05);
      if (anyOnLine()) {
        drive(0.0, 0.0);
        return true;
      }
    }
    const double sweeps[3][2] = {{0.5, 0.7}, {-0.5, 1.4}, {0.5, 0.7}};
    for (const auto & [w, secs] : sweeps) {
      const double end = mono() + secs;
      while (mono() < end) {
        irOverride(0.5);
        drive(0.0, w);
        pause(0.05);
        if (anyOnLine()) {
          drive(0.0, 0.0);
          return true;
        }
      }
    }
    drive(0.0, 0.0);
    return false;
  }

  void save()
  {
    setState("SAVING", "map, pose graph, hazards, report");
    char stamp[32];
    const std::time_t now_t = std::time(nullptr);
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&now_t));
    const std::filesystem::path out = std::filesystem::path(save_dir_) / stamp;
    std::filesystem::create_directories(out);
    report_["saved_to"] = out.string();
    // map.pgm / map.yaml written here from /map (slam_toolbox's save_map
    // shells out to another program, which was the one thing that failed)
    try {
      writeMap((out / "map").string());
      report_["map_saved"] = true;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "could not write the map: %s", e.what());
      report_["map_saved"] = false;
    }
    auto pg = std::make_shared<slam_toolbox::srv::SerializePoseGraph::Request>();
    pg->filename = (out / "posegraph").string();
    const auto pg_res = call<slam_toolbox::srv::SerializePoseGraph>(serialize_cli_, pg, 20.0);
    report_["posegraph_saved"] = pg_res != nullptr && pg_res->result == 0;
    auto hz = std::make_shared<scout_interfaces::srv::SaveTo::Request>();
    hz->directory = out.string();
    const auto hz_res = call<scout_interfaces::srv::SaveTo>(save_hazards_cli_, hz);
    report_["hazards_saved"] = hz_res != nullptr && hz_res->success;
    std::map<std::string, int> counts;
    std::vector<std::string> order;
    double distance;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      static const char * names[] = {"cliff", "tape", "boundary", "sonar"};
      for (const auto & h : hazards_) {
        const std::string name = (h.type >= 0 && h.type < 4) ? names[h.type] :
          std::to_string(h.type);
        if (!counts.count(name)) {order.push_back(name);}
        ++counts[name];
      }
      distance = distance_;
    }
    YAML::Node cells(YAML::NodeType::Map);
    for (const auto & name : order) {cells[name] = counts[name];}
    report_["hazard_cells"] = cells;
    report_["distance_m"] = num(distance, 2);
    report_["mission_seconds"] = num(mono() - t0_, 1);
    try {
      render((out / "mission_map.png").string());
      report_["picture"] = "mission_map.png";
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "could not render the picture: %s", e.what());
    }
    const std::string text = dump(report_);
    std::ofstream(out / "mission_report.yaml") << text;
    RCLCPP_INFO(get_logger(), "report:\n%s", text.c_str());
  }

  // nav2_map_server format: base.pgm (trinary) + base.yaml.
  void writeMap(const std::string & base)
  {
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr g;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      g = grid_;
    }
    if (!g) {throw std::runtime_error("no map received");}
    const int w = static_cast<int>(g->info.width), h = static_cast<int>(g->info.height);
    std::string pixels(static_cast<size_t>(w) * h, '\0');
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        const int v = g->data[static_cast<size_t>(y) * w + x];
        const int c = v < 0 ? 205 : (v >= 65 ? 0 : (v <= 25 ? 254 : 205));
        pixels[static_cast<size_t>(h - 1 - y) * w + x] = static_cast<char>(c);  // PGM: top first
      }
    }
    std::ofstream pgm(base + ".pgm", std::ios::binary);
    pgm << "P5\n# scout\n" << w << " " << h << "\n255\n" << pixels;
    if (!pgm) {throw std::runtime_error("cannot write " + base + ".pgm");}
    const auto & o = g->info.origin.position;
    const auto & q = g->info.origin.orientation;
    const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    char text[512];
    std::snprintf(text, sizeof(text),
      "image: %s.pgm\nmode: trinary\nresolution: %.4f\norigin: [%.4f, %.4f, %.4f]\n"
      "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n",
      std::filesystem::path(base).filename().c_str(), g->info.resolution, o.x, o.y, yaw);
    std::ofstream(base + ".yaml") << text;
  }

  void render(const std::string & path, int scale = 3)
  {
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr g;
    std::vector<Pose> trail;
    std::vector<Hazard> hz;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      g = grid_;
      trail = path_;
      hz = hazards_;
    }
    if (!g) {throw std::runtime_error("no map received");}
    const int w = static_cast<int>(g->info.width), h = static_cast<int>(g->info.height);
    const double res = g->info.resolution;
    const double ox = g->info.origin.position.x, oy = g->info.origin.position.y;
    std::vector<uint8_t> img(static_cast<size_t>(w) * h * 3);
    auto px = [&](int x, int y) {return &img[(static_cast<size_t>(h - 1 - y) * w + x) * 3];};
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        const int v = g->data[static_cast<size_t>(y) * w + x];
        const uint8_t c = v < 0 ? 205 : (v >= 65 ? 0 : (v <= 25 ? 255 : 128));
        std::fill(px(x, y), px(x, y) + 3, c);
      }
    }
    auto put = [&](double wx, double wy, std::array<uint8_t, 3> rgb, int r = 0) {
        const int cx = static_cast<int>((wx - ox) / res), cy = static_cast<int>((wy - oy) / res);
        for (int dy = -r; dy <= r; ++dy) {
          for (int dx = -r; dx <= r; ++dx) {
            const int x = cx + dx, y = cy + dy;
            if (x >= 0 && x < w && y >= 0 && y < h) {std::copy(rgb.begin(), rgb.end(), px(x, y));}
          }
        }
      };
    static const std::array<uint8_t, 3> hazard_rgb[] = {
      {220, 30, 30}, {255, 140, 0}, {210, 50, 150}, {40, 120, 255}};
    for (const auto & p : trail) {put(p.x, p.y, {60, 160, 60});}
    for (const auto & z : hz) {
      put(z.x, z.y, (z.type >= 0 && z.type < 4) ? hazard_rgb[z.type] :
        std::array<uint8_t, 3>{255, 0, 255});
    }
    if (home_) {put(home_->x, home_->y, {0, 110, 0}, 2);}
    const int bw = w * scale, bh = h * scale;
    std::vector<uint8_t> big(static_cast<size_t>(bw) * bh * 3);
    for (int y = 0; y < bh; ++y) {
      for (int x = 0; x < bw; ++x) {
        const uint8_t * src = &img[(static_cast<size_t>(y / scale) * w + x / scale) * 3];
        std::copy(src, src + 3, &big[(static_cast<size_t>(y) * bw + x) * 3]);
      }
    }
    writePng(path, bw, bh, big);
  }

  // parameters
  double start_delay_, explore_timeout_;
  bool return_home_;
  std::string dock_mode_, save_dir_;
  double dock_length_, predock_, dock_speed_, line_gain_, sensor_x_;
  std::string map_frame_, base_frame_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<MissionStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr override_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr dock_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr checker_pub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_;
  rclcpp::Client<Trigger>::SharedPtr explore_start_, explore_stop_;
  rclcpp::Client<slam_toolbox::srv::SerializePoseGraph>::SharedPtr serialize_cli_;
  rclcpp::Client<scout_interfaces::srv::SaveTo>::SharedPtr save_hazards_cli_;
  rclcpp::Subscription<BaseState>::SharedPtr base_sub_;
  rclcpp::Subscription<ExplorerStatus>::SharedPtr explorer_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr safety_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr hazard_sub_;
  rclcpp::TimerBase::SharedPtr status_timer_, path_timer_;

  // shared with the executor threads
  std::mutex mutex_;
  BaseState::ConstSharedPtr base_;
  ExplorerStatus::ConstSharedPtr explorer_;
  std::string safety_ = "ok";
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;
  std::vector<Hazard> hazards_;
  std::string state_ = "WAITING", detail_;
  std::vector<Pose> path_;
  double distance_ = 0.0;
  double t0_ = 0.0;

  // main thread only
  std::optional<Pose> home_;
  bool docked_ = false;
  YAML::Node report_{YAML::NodeType::Map};
};

}  // namespace scout_mission

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<scout_mission::MissionManager>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});
  int code = 0;
  try {
    node->run();
    while (rclcpp::ok()) {std::this_thread::sleep_for(std::chrono::seconds(1));}
  } catch (const scout_mission::Shutdown &) {
  } catch (const std::exception & e) {
    if (rclcpp::ok()) {  // after Ctrl-C, publishing just fails: not worth a report
      RCLCPP_FATAL(node->get_logger(), "mission failed: %s", e.what());
      code = 1;
    }
  }
  if (rclcpp::ok()) {node->drive(0.0, 0.0);}
  executor.cancel();
  spinner.join();
  node.reset();
  rclcpp::shutdown();
  return code;
}
