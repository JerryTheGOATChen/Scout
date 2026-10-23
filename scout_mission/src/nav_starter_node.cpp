// Starts Nav2 once localization exists.
//
// Nav2's costmaps refuse to activate (and the whole bringup aborts) if they ask
// for map -> base_footprint before SLAM can answer: before its first scan, or,
// since slam_toolbox stamps map -> odom ahead of time, for a moment after. So the
// lifecycle manager runs with autostart off, and this node calls STARTUP once
// that transform has been answerable for a little while. Then it exits.
#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include "nav2_msgs/srv/manage_lifecycle_nodes.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace scout_mission
{

using ManageLifecycleNodes = nav2_msgs::srv::ManageLifecycleNodes;

namespace
{

double mono()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

class NavStarter : public rclcpp::Node
{
public:
  NavStarter()
  : Node("nav_starter"), steady_(RCL_STEADY_TIME)
  {
    global_frame_ = declare_parameter("global_frame", "map");
    base_frame_ = declare_parameter("base_frame", "base_footprint");
    settle_ = declare_parameter("settle_seconds", 1.5);
    const std::string manager = declare_parameter("manager", "lifecycle_manager_navigation");
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    client_ = create_client<ManageLifecycleNodes>(manager + "/manage_nodes");
    started_waiting_ = mono();
    timer_ = create_wall_timer(std::chrono::milliseconds(250), [this]() {tick();});
  }

  bool done() const {return done_;}

private:
  void tick()
  {
    if (done_) {return;}
    if (pending_) {
      if (pending_->wait_for(std::chrono::seconds(0)) != std::future_status::ready) {return;}
      const auto r = pending_->get();
      pending_.reset();
      if (r && r->success) {
        RCLCPP_INFO(get_logger(), "Nav2 is up");
        done_ = true;
      } else {
        RCLCPP_ERROR(get_logger(), "Nav2 startup failed; retrying in 2 s");
        ok_since_ = mono() + 2.0;
      }
      return;
    }
    if (!tf_buffer_->canTransform(global_frame_, base_frame_, tf2::TimePointZero)) {
      ok_since_.reset();
      if (mono() - started_waiting_ > 30.0) {
        RCLCPP_WARN_THROTTLE(get_logger(), steady_, 15000,
          "still no %s -> %s: is SLAM running?", global_frame_.c_str(), base_frame_.c_str());
      }
      return;
    }
    const double now = mono();
    if (!ok_since_) {ok_since_ = now;}
    if (now - *ok_since_ < settle_ || !client_->service_is_ready()) {return;}
    RCLCPP_INFO(get_logger(), "localization is up: starting Nav2");
    auto req = std::make_shared<ManageLifecycleNodes::Request>();
    req->command = ManageLifecycleNodes::Request::STARTUP;
    pending_.emplace(client_->async_send_request(req).share());
  }

  std::string global_frame_, base_frame_;
  double settle_;
  rclcpp::Clock steady_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Client<ManageLifecycleNodes>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::optional<rclcpp::Client<ManageLifecycleNodes>::SharedFuture> pending_;
  std::optional<double> ok_since_;
  double started_waiting_ = 0.0;
  bool done_ = false;
};

}  // namespace scout_mission

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<scout_mission::NavStarter>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  while (rclcpp::ok() && !node->done()) {exec.spin_once(std::chrono::milliseconds(100));}
  rclcpp::shutdown();
  return 0;
}
