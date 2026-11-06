// Mirror filter: sits between the lidar and everything that uses it.
//
//   scan_raw + sonar/range -> MirrorTracker -> scan
//
// Beams that pass through a confirmed mirror come out cut off at the glass, so
// odometry, SLAM and the costmaps see a wall instead of a fake room. Everything
// else passes through untouched, as does every scan until a mirror is confirmed.
//
// Publishes mirrors/markers (LINE_LIST, one pair of points per confirmed
// mirror; latched).
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "scout_hazards/mirror_tracker.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"

namespace scout_hazards
{

class MirrorFilterNode : public rclcpp::Node
{
public:
  MirrorFilterNode()
  : Node("mirror_filter")
  {
    map_frame_ = declare_parameter("map_frame", "map");
    scan_max_age_ = declare_parameter("scan_max_age", 0.3);
    MirrorParams p;
    p.echo_std = declare_parameter("echo_std", p.echo_std);
    p.point_std = declare_parameter("point_std", p.point_std);
    p.max_echo = declare_parameter("max_echo", p.max_echo);
    p.min_echoes = declare_parameter("min_echoes", p.min_echoes);
    p.min_width = declare_parameter("min_width", p.min_width);
    p.min_reflect_ratio = declare_parameter("min_reflect_ratio", p.min_reflect_ratio);
    tracker_ = MirrorTracker(p);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(
      "mirrors/markers", rclcpp::QoS(1).transient_local());
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan_raw", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {onScan(*m);});
    range_sub_ = create_subscription<sensor_msgs::msg::Range>(
      "sonar/range", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Range::ConstSharedPtr m) {onRange(*m);});
    status_timer_ = create_wall_timer(std::chrono::seconds(10), [this]() {logStatus();});
  }

private:
  struct Pose {Eigen::Vector2d p; double yaw;};

  // The pose at t; if that moment is too new for TF, the latest one up to
  // max_lag older (the robot moves ~2 cm in 0.1 s).
  std::optional<Pose> lookup(const std::string & frame, const rclcpp::Time & t, double max_lag = 0.12)
  {
    try {
      auto tf = tf_buffer_->lookupTransform(map_frame_, frame, tf2::TimePointZero);
      if ((t - rclcpp::Time(tf.header.stamp)).seconds() > max_lag) {return std::nullopt;}
      if (tf_buffer_->canTransform(map_frame_, frame, t)) {
        tf = tf_buffer_->lookupTransform(map_frame_, frame, t);
      }
      const auto & q = tf.transform.rotation;
      return Pose{{tf.transform.translation.x, tf.transform.translation.y},
        std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
    } catch (const tf2::TransformException &) {
      return std::nullopt;  // SLAM isn't up yet, or this moment is too new
    }
  }

  void logStatus()
  {
    std::string tracks;
    for (const auto & t : tracker_.tracks()) {
      char b[300];
      const Eigen::Vector2d a = t.end(t.s_min), e = t.end(t.s_max);
      std::snprintf(b, sizeof(b), " [%s (%.2f,%.2f)-(%.2f,%.2f) %d echoes, moved %.2f m, +-%.1f cm "
        "+-%.1f deg, %.2f m wide, reflections match %.0f%% over %d scans, sound through %.0f%%]", t.confirmed ? "MIRROR" : (t.rejected ? "not a mirror" : "maybe"), a.x(), a.y(),
        e.x(), e.y(), t.echoes, t.baseline,
        100 * std::sqrt(t.plane.covariance()(0, 0)),
        180 / M_PI * std::sqrt(t.plane.covariance()(1, 1)), t.s_max - t.s_min,
        100.0 * t.reflectRatio(), t.scans, 100.0 * t.throughShare());
      tracks += b;
    }
    const auto & c = tracker_.counts();
    RCLCPP_INFO(get_logger(), "scans %d (no pose %d), echoes %d (no pose %d, stale %d; out of "
      "range %d, joined a plane %d, lidar agrees %d, candidates %d, planes started %d)%s",
      n_scans_, n_scan_no_pose_, n_echoes_, n_echo_no_pose_, n_echo_stale_, c.short_or_long,
      c.joined, c.lidar_agrees, c.candidates, c.seeds, tracks.c_str());
  }

  void onScan(const sensor_msgs::msg::LaserScan & msg)
  {
    sensor_msgs::msg::LaserScan out = msg;
    const rclcpp::Time stamp(msg.header.stamp);
    ++n_scans_;
    const auto pose = lookup(msg.header.frame_id, stamp);
    if (!pose) {++n_scan_no_pose_;}
    if (pose) {
      WorldScan scan;
      scan.origin = pose->p;
      scan.angles.reserve(msg.ranges.size());
      scan.ranges.reserve(msg.ranges.size());
      for (size_t i = 0; i < msg.ranges.size(); ++i) {
        const double r = msg.ranges[i];
        scan.angles.push_back(pose->yaw + msg.angle_min + i * msg.angle_increment);
        scan.ranges.push_back(std::isfinite(r) && r >= msg.range_min ? r :
          std::numeric_limits<double>::infinity());
      }
      const size_t confirmed_before = confirmedCount();
      tracker_.addScan(scan);
      if (confirmedCount() != confirmed_before) {reportMirrors(stamp);}
      latest_ = scan;
      latest_stamp_ = stamp;
      if (tracker_.clean(scan) > 0) {
        for (size_t i = 0; i < msg.ranges.size(); ++i) {
          if (scan.ranges[i] < std::numeric_limits<double>::infinity()) {
            out.ranges[i] = static_cast<float>(std::min<double>(msg.ranges[i], scan.ranges[i]));
          }
        }
      }
    }
    scan_pub_->publish(out);
  }

  void onRange(const sensor_msgs::msg::Range & m)
  {
    if (!latest_ || !std::isfinite(m.range) || m.range >= m.max_range - 1e-3) {return;}
    const rclcpp::Time t(m.header.stamp);
    ++n_echoes_;
    if (std::abs((t - latest_stamp_).seconds()) > scan_max_age_) {
      ++n_echo_stale_;
      return;
    }
    const auto pose = lookup(m.header.frame_id, t);
    if (!pose) {
      ++n_echo_no_pose_;
      return;
    }
    tracker_.addEcho(pose->p, pose->yaw, m.field_of_view / 2.0, m.range, *latest_);
  }

  size_t confirmedCount() const
  {
    size_t n = 0;
    for (const auto & t : tracker_.tracks()) {n += t.confirmed ? 1 : 0;}
    return n;
  }

  void reportMirrors(const rclcpp::Time & stamp)
  {
    visualization_msgs::msg::Marker mk;
    mk.header.frame_id = map_frame_;
    mk.header.stamp = stamp;
    mk.ns = "mirrors";
    mk.type = visualization_msgs::msg::Marker::LINE_LIST;
    mk.scale.x = 0.05;
    mk.color.r = 1.0f;
    mk.color.g = 0.2f;
    mk.color.b = 0.8f;
    mk.color.a = 1.0f;
    mk.pose.orientation.w = 1.0;
    for (const auto & t : tracker_.tracks()) {
      if (!t.confirmed) {continue;}
      for (const double s : {t.s_min, t.s_max}) {
        geometry_msgs::msg::Point pt;
        pt.x = t.end(s).x();
        pt.y = t.end(s).y();
        pt.z = 0.2;
        mk.points.push_back(pt);
      }
      RCLCPP_WARN(get_logger(),
        "mirror at (%.2f, %.2f)-(%.2f, %.2f): %d echoes, %.0f%% of what's behind it matches the "
        "room, plane +-%.1f cm", t.end(t.s_min).x(), t.end(t.s_min).y(), t.end(t.s_max).x(),
        t.end(t.s_max).y(), t.echoes, 100.0 * t.reflectRatio(),
        100.0 * std::sqrt(t.plane.covariance()(0, 0)));
    }
    marker_pub_->publish(mk);
  }

  std::string map_frame_;
  double scan_max_age_;
  MirrorTracker tracker_;
  std::optional<WorldScan> latest_;
  rclcpp::Time latest_stamp_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_sub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  int n_scans_{0}, n_scan_no_pose_{0}, n_echoes_{0}, n_echo_no_pose_{0}, n_echo_stale_{0};
};

}  // namespace scout_hazards

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scout_hazards::MirrorFilterNode>());
  rclcpp::shutdown();
  return 0;
}
