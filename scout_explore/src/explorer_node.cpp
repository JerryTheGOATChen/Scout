// Frontier explorer: picks the next place to look and sends Nav2 there.
//
// Once a second (and right after a new hazard appears) it searches the global
// costmap for frontiers, scores them, and keeps or replaces the current goal:
//   utility = info_weight * unknown area + size_weight * frontier length
//           - distance_weight * path length - turn_weight * turn needed
// It drops a goal as soon as its frontier is gone (no need to arrive), when
// the robot stops making progress, or when Nav2 gives up; failed places are
// blacklisted. "Done" = no reachable frontier for a few cycles in a row.
//
// Services ~/start, ~/stop (std_srvs/Trigger). Publishes explore/status
// (scout_interfaces/ExplorerStatus) and explore/frontiers (markers).
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "map_msgs/msg/occupancy_grid_update.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "scout_explore/frontier_search.hpp"
#include "scout_interfaces/msg/drop_event.hpp"
#include "scout_interfaces/msg/explorer_status.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace scout_explore
{

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;
using Status = scout_interfaces::msg::ExplorerStatus;

struct Blacklisted
{
  double x, y;
  rclcpp::Time until;
};

class ExplorerNode : public rclcpp::Node
{
public:
  ExplorerNode()
  : Node("explorer")
  {
    map_frame_ = declare_parameter("map_frame", "map");
    robot_frame_ = declare_parameter("robot_frame", "base_footprint");
    const std::string costmap_topic = declare_parameter("costmap_topic", "global_costmap/costmap");
    period_ = declare_parameter("planner_period", 1.0);
    info_w_ = declare_parameter("info_weight", 1.0);
    size_w_ = declare_parameter("size_weight", 0.5);
    dist_w_ = declare_parameter("distance_weight", 1.0);
    turn_w_ = declare_parameter("turn_weight", 0.4);
    hysteresis_ = declare_parameter("switch_margin", 0.8);
    min_goal_dist_ = declare_parameter("min_goal_distance", 0.35);
    reached_radius_ = declare_parameter("frontier_gone_radius", 0.35);
    progress_timeout_ = declare_parameter("progress_timeout", 20.0);
    min_progress_ = declare_parameter("min_progress", 0.15);
    blacklist_radius_ = declare_parameter("blacklist_radius", 0.45);
    blacklist_duration_ = declare_parameter("blacklist_duration", 300.0);
    done_cycles_ = declare_parameter("done_confirmations", 4);
    strikes_needed_ = declare_parameter("failures_before_blacklist", 2);
    drop_pause_ = declare_parameter("drop_pause", 3.0);
    min_known_ = declare_parameter("min_known_area", 1.0);
    search_.min_frontier_size = declare_parameter("min_frontier_size", 0.20);
    search_.max_frontier_length = declare_parameter("max_frontier_length", 1.2);
    search_.max_goal_cost = declare_parameter("max_goal_cost", 60);
    search_.goal_backoff = declare_parameter("goal_backoff", 0.15);
    search_.info_radius = declare_parameter("info_radius", 1.0);
    search_.min_unknown_area = declare_parameter("min_unknown_area", 0.08);
    search_.cost_weight = declare_parameter("cost_weight", 2.0);
    const bool autostart = declare_parameter("autostart", false);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    nav_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      costmap_topic, rclcpp::QoS(1).transient_local().reliable(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {onGrid(*m);});
    update_sub_ = create_subscription<map_msgs::msg::OccupancyGridUpdate>(
      costmap_topic + "_updates", 10,
      [this](map_msgs::msg::OccupancyGridUpdate::ConstSharedPtr m) {onUpdate(*m);});
    hazard_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "hazards/cloud", rclcpp::QoS(1).transient_local().reliable(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
        if (m->width != last_hazards_) {
          last_hazards_ = m->width;
          replan_soon_ = true;  // costmap needs a moment to include it
          replan_at_ = now() + rclcpp::Duration::from_seconds(1.2);
        }
      });
    // A drop-off or tape line under the sensors: stop chasing the current goal
    // (it may lie beyond the edge), let the supervisor back away and the
    // costmaps take in the new hazard, then choose again.
    drop_sub_ = create_subscription<scout_interfaces::msg::DropEvent>(
      "safety/drop_events", 10, [this](scout_interfaces::msg::DropEvent::ConstSharedPtr m) {
        if (state_ != Status::EXPLORING ||
        m->kind == scout_interfaces::msg::DropEvent::LIFTED) {return;}
        RCLCPP_INFO(get_logger(), "line sensors found a boundary: pausing to replan");
        cancelGoal();
        hold_until_ = now() + rclcpp::Duration::from_seconds(drop_pause_);
        replan_soon_ = true;
        replan_at_ = hold_until_;
      });
    status_pub_ = create_publisher<Status>("explore/status", rclcpp::QoS(1).transient_local());
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("explore/frontiers", 1);
    start_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/start", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        start();
        res->success = true;
        res->message = "exploring";
      });
    stop_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/stop", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        stop(Status::STOPPED, "stopped by request");
        res->success = true;
        res->message = "stopped";
      });
    timer_ = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(period_ * 1000)), [this]() {tick();});
    fast_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {
          if (replan_soon_ && now() >= replan_at_) {
            replan_soon_ = false;
            tick();
          }
        });
    publishStatus("idle");
    if (autostart) {start();}
  }

private:
  void start()
  {
    state_ = Status::EXPLORING;
    no_frontier_cycles_ = 0;
    blacklist_.clear();
    progress_ref_.reset();
    RCLCPP_INFO(get_logger(), "exploration started");
    tick();
  }

  void stop(uint8_t state, const std::string & why)
  {
    if (goal_handle_) {
      nav_->async_cancel_goal(goal_handle_);
      goal_handle_.reset();
    }
    has_goal_ = false;
    state_ = state;
    RCLCPP_INFO(get_logger(), "exploration ended: %s", why.c_str());
    publishStatus(why);
  }

  void onGrid(const nav_msgs::msg::OccupancyGrid & m)
  {
    grid_.width = m.info.width;
    grid_.height = m.info.height;
    grid_.resolution = m.info.resolution;
    grid_.origin_x = m.info.origin.position.x;
    grid_.origin_y = m.info.origin.position.y;
    grid_.data = m.data;
    have_grid_ = true;
  }

  void onUpdate(const map_msgs::msg::OccupancyGridUpdate & u)
  {
    if (!have_grid_) {return;}
    for (unsigned y = 0; y < u.height; ++y) {
      for (unsigned x = 0; x < u.width; ++x) {
        const int gx = u.x + x, gy = u.y + y;
        if (grid_.inBounds(gx, gy)) {grid_.data[grid_.index(gx, gy)] = u.data[y * u.width + x];}
      }
    }
  }

  bool robotPose(double & x, double & y, double & yaw)
  {
    try {
      auto tf = tf_buffer_->lookupTransform(map_frame_, robot_frame_, tf2::TimePointZero);
      x = tf.transform.translation.x;
      y = tf.transform.translation.y;
      const auto & q = tf.transform.rotation;
      yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      return true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no robot pose: %s", e.what());
      return false;
    }
  }

  bool blacklisted(double x, double y)
  {
    const auto t = now();
    for (const auto & b : blacklist_) {
      if (t < b.until && std::hypot(x - b.x, y - b.y) < blacklist_radius_) {return true;}
    }
    return false;
  }

  // A place is blacklisted after `strikes` failures: a single failure is often
  // transient (TF hiccup, costmap not updated yet).
  void blacklist(double x, double y, const std::string & why, bool immediate = false)
  {
    ++goals_failed_;
    int & n = strikes_[cellKey(x, y)];
    if (!immediate && ++n < strikes_needed_) {
      RCLCPP_INFO(get_logger(), "goal (%.2f, %.2f) failed (%s); will retry", x, y, why.c_str());
      return;
    }
    blacklist_.push_back({x, y, now() + rclcpp::Duration::from_seconds(blacklist_duration_)});
    RCLCPP_WARN(get_logger(), "giving up on (%.2f, %.2f): %s", x, y, why.c_str());
  }

  int64_t cellKey(double x, double y) const
  {
    const double c = blacklist_radius_;
    return (static_cast<int64_t>(std::floor(x / c)) << 32) ^
           (static_cast<int64_t>(std::floor(y / c)) & 0xffffffffLL);
  }

  void tick()
  {
    if (state_ != Status::EXPLORING) {return;}
    if (now() < hold_until_) {return;}
    if (!have_grid_) {
      publishStatus("waiting for the costmap");
      return;
    }
    double rx, ry, ryaw;
    if (!robotPose(rx, ry, ryaw)) {return;}
    if (!nav_->action_server_is_ready()) {
      publishStatus("waiting for Nav2");
      return;
    }

    const SearchResult sr = findFrontiers(grid_, rx, ry, search_);
    known_m2_ = sr.known_m2;
    struct Scored {const Frontier * f; double u;};
    std::vector<Scored> cands;
    for (const auto & f : sr.frontiers) {
      if (blacklisted(f.goal_x, f.goal_y)) {continue;}
      if (std::hypot(f.goal_x - rx, f.goal_y - ry) < min_goal_dist_) {
        // standing on it: it will resolve itself as the robot turns/moves
        continue;
      }
      const double turn = std::abs(std::remainder(
          std::atan2(f.goal_y - ry, f.goal_x - rx) - ryaw, 2 * M_PI));
      const double u = info_w_ * f.unknown_m2 + size_w_ * f.size_m - dist_w_ * f.path_m -
        turn_w_ * turn;
      cands.push_back({&f, u});
    }
    publishFrontiers(sr);
    frontier_count_ = cands.size();

    // Progress check on the current goal.
    if (has_goal_) {
      if (!progress_ref_ || std::hypot(rx - progress_ref_->first, ry - progress_ref_->second) >
        min_progress_)
      {
        progress_ref_ = std::make_pair(rx, ry);
        progress_time_ = now();
      } else if ((now() - progress_time_).seconds() > progress_timeout_) {
        blacklist(goal_x_, goal_y_, "no progress", true);
        cancelGoal();
      }
    }

    if (cands.empty()) {
      if (sr.known_m2 < min_known_) {
        publishStatus("map too small to judge; waiting");
        return;
      }
      if (++no_frontier_cycles_ >= done_cycles_) {
        stop(Status::DONE, "no reachable frontiers left");
      } else {
        publishStatus("no frontier (confirming)");
      }
      return;
    }
    no_frontier_cycles_ = 0;
    auto best = std::max_element(
      cands.begin(), cands.end(), [](const Scored & a, const Scored & b) {return a.u < b.u;});

    if (has_goal_) {
      // Is the current goal's frontier still there?
      bool still_there = false;
      double current_u = -1e9;
      for (const auto & c : cands) {
        if (std::hypot(c.f->goal_x - goal_x_, c.f->goal_y - goal_y_) < reached_radius_) {
          still_there = true;
          current_u = std::max(current_u, c.u);
        }
      }
      if (still_there && best->u < current_u + hysteresis_) {
        goal_u_ = current_u;
        publishStatus("exploring");
        return;  // keep going
      }
      if (!still_there) {
        RCLCPP_INFO(get_logger(), "frontier at (%.2f, %.2f) explored", goal_x_, goal_y_);
      }
    }
    sendGoal(best->f->goal_x, best->f->goal_y, rx, ry, best->u);
  }

  void sendGoal(double gx, double gy, double rx, double ry, double utility)
  {
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = map_frame_;
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = gx;
    goal.pose.pose.position.y = gy;
    const double yaw = std::atan2(gy - ry, gx - rx);
    goal.pose.pose.orientation.z = std::sin(yaw / 2);
    goal.pose.pose.orientation.w = std::cos(yaw / 2);
    const int seq = ++goal_seq_;
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions opts;
    opts.goal_response_callback = [this, seq](const GoalHandle::SharedPtr & h) {
        if (seq != goal_seq_) {return;}
        if (!h) {
          RCLCPP_WARN(get_logger(), "Nav2 rejected the goal");
          blacklist(goal_x_, goal_y_, "rejected");
          has_goal_ = false;
          return;
        }
        goal_handle_ = h;
      };
    opts.result_callback = [this, seq, gx, gy](const GoalHandle::WrappedResult & r) {
        if (seq != goal_seq_) {return;}  // an older goal we replaced
        goal_handle_.reset();
        has_goal_ = false;
        const bool aborted = r.code == rclcpp_action::ResultCode::ABORTED;
        if (aborted) {
          blacklist(gx, gy, "Nav2 aborted");
        }
        if (state_ == Status::EXPLORING) {
          // after a failure, give whatever went wrong a moment before retrying
          replan_soon_ = true;
          replan_at_ = now() + rclcpp::Duration::from_seconds(aborted ? 2.0 : 0.0);
          hold_until_ = replan_at_;
        }
      };
    nav_->async_send_goal(goal, opts);
    has_goal_ = true;
    goal_x_ = gx;
    goal_y_ = gy;
    goal_u_ = utility;
    ++goals_sent_;
    progress_ref_.reset();
    progress_time_ = now();
    RCLCPP_INFO(get_logger(), "goal (%.2f, %.2f), utility %.2f", gx, gy, utility);
    publishStatus("exploring");
  }

  void cancelGoal()
  {
    ++goal_seq_;
    if (goal_handle_) {nav_->async_cancel_goal(goal_handle_);}
    goal_handle_.reset();
    has_goal_ = false;
  }

  void publishStatus(const std::string & msg)
  {
    Status s;
    s.header.stamp = now();
    s.header.frame_id = map_frame_;
    s.state = state_;
    s.frontiers = frontier_count_;
    s.goals_sent = goals_sent_;
    s.goals_failed = goals_failed_;
    s.blacklisted = blacklist_.size();
    s.known_area_m2 = known_m2_;
    s.has_goal = has_goal_;
    s.goal.x = goal_x_;
    s.goal.y = goal_y_;
    s.goal_utility = goal_u_;
    s.message = msg;
    status_pub_->publish(s);
  }

  void publishFrontiers(const SearchResult & sr)
  {
    visualization_msgs::msg::MarkerArray arr;
    visualization_msgs::msg::Marker cells;
    cells.header.frame_id = map_frame_;
    cells.header.stamp = now();
    cells.ns = "frontier_cells";
    cells.type = visualization_msgs::msg::Marker::POINTS;
    cells.scale.x = cells.scale.y = grid_.resolution;
    cells.color.r = 0.1f;
    cells.color.g = 0.9f;
    cells.color.b = 0.3f;
    cells.color.a = 0.9f;
    cells.pose.orientation.w = 1.0;
    visualization_msgs::msg::Marker goals = cells;
    goals.ns = "frontier_goals";
    goals.id = 1;
    goals.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    goals.scale.x = goals.scale.y = goals.scale.z = 0.08;
    goals.color.r = 1.0f;
    goals.color.g = 0.8f;
    goals.color.b = 0.0f;
    for (const auto & f : sr.frontiers) {
      for (const auto & c : f.cells) {
        geometry_msgs::msg::Point p;
        p.x = c.first;
        p.y = c.second;
        cells.points.push_back(p);
      }
      geometry_msgs::msg::Point g;
      g.x = f.goal_x;
      g.y = f.goal_y;
      g.z = 0.05;
      goals.points.push_back(g);
    }
    arr.markers.push_back(cells);
    arr.markers.push_back(goals);
    marker_pub_->publish(arr);
  }

  std::string map_frame_, robot_frame_;
  double period_, info_w_, size_w_, dist_w_, turn_w_, hysteresis_, min_goal_dist_;
  double reached_radius_, progress_timeout_, min_progress_, blacklist_radius_;
  double blacklist_duration_, min_known_;
  int done_cycles_;
  int strikes_needed_;
  double drop_pause_;
  rclcpp::Subscription<scout_interfaces::msg::DropEvent>::SharedPtr drop_sub_;
  std::unordered_map<int64_t, int> strikes_;
  SearchParams search_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  rclcpp::Subscription<map_msgs::msg::OccupancyGridUpdate>::SharedPtr update_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr hazard_sub_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_, stop_srv_;
  rclcpp::TimerBase::SharedPtr timer_, fast_timer_;

  Grid grid_;
  bool have_grid_{false};
  uint8_t state_{Status::IDLE};
  bool has_goal_{false};
  double goal_x_{0}, goal_y_{0}, goal_u_{0};
  int goal_seq_{0};
  GoalHandle::SharedPtr goal_handle_;
  std::optional<std::pair<double, double>> progress_ref_;
  rclcpp::Time progress_time_{0, 0, RCL_ROS_TIME};
  std::vector<Blacklisted> blacklist_;
  int no_frontier_cycles_{0};
  uint32_t goals_sent_{0}, goals_failed_{0}, frontier_count_{0};
  double known_m2_{0.0};
  uint32_t last_hazards_{0};
  bool replan_soon_{false};
  rclcpp::Time replan_at_{0, 0, RCL_ROS_TIME};
  rclcpp::Time hold_until_{0, 0, RCL_ROS_TIME};
};

}  // namespace scout_explore

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scout_explore::ExplorerNode>());
  rclcpp::shutdown();
  return 0;
}
