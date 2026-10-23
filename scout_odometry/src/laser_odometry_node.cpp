// Laser odometry: where the robot moved between lidar scans.
//
// The ELEGOO car has no wheel encoders and (V2/V3) no IMU, so the lidar is its
// only motion sensor. Each scan is matched to the latest keyframe with
// point-to-line ICP (icp2d.cpp). MotionPrior (motion_prior.hpp) predicts the
// motion between scans, which both seeds the match and "deskews" the scan
// (the robot moves while the lidar spins).
//
// Publishes odom_laser (nav_msgs/Odometry): pose and body velocity with a
// covariance from the match quality. With publish_tf (the default: no IMU) it
// is the robot's odometry: odom_frame -> base_frame on TF at each scan, a
// prediction of that transform for "now" at predict_rate in between, and the
// same message on odometry/filtered. With an IMU, an EKF fuses this with the
// gyro instead and owns the transform.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "scout_odometry/icp2d.hpp"
#include "scout_odometry/motion_prior.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace scout_odometry
{

namespace
{

Rates operator+(const Rates & a, const Rates & b) {return {a.v + b.v, a.w + b.w};}
Rates operator*(const Rates & a, double k) {return {a.v * k, a.w * k};}

// Timestamped samples, averaged over a time window.
template<typename T>
class SampleWindow
{
public:
  explicit SampleWindow(size_t capacity)
  : capacity_(capacity) {}

  void add(double t, const T & value)
  {
    samples_.push_back({t, value});
    while (samples_.size() > capacity_) {samples_.pop_front();}
  }

  // Mean over [t0, t1], or nothing if the samples stop before t1 - max_lag.
  std::optional<T> mean(double t0, double t1, double max_lag) const
  {
    if (samples_.empty() || samples_.back().t < t1 - max_lag) {return std::nullopt;}
    T sum{};
    int n = 0;
    for (const auto & s : samples_) {
      if (s.t >= t0 - 0.01 && s.t <= t1 + 0.01) {
        sum = sum + s.value;
        ++n;
      }
    }
    if (n == 0) {return std::nullopt;}
    return sum * (1.0 / n);
  }

private:
  struct Sample {double t; T value;};
  size_t capacity_;
  std::deque<Sample> samples_;
};

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

class LaserOdometryNode : public rclcpp::Node
{
public:
  LaserOdometryNode()
  : Node("laser_odometry"), gyro_(400), cmd_(200)
  {
    base_frame_ = declare_parameter("base_frame", "base_footprint");
    odom_frame_ = declare_parameter("odom_frame", "odom_laser");
    range_min_ = declare_parameter("range_min", 0.15);
    range_max_ = declare_parameter("range_max", 10.0);
    voxel_ = declare_parameter("voxel_size", 0.02);
    kf_dist_ = declare_parameter("keyframe_distance", 0.15);
    kf_angle_ = declare_parameter("keyframe_angle", 0.20);
    kf_min_ratio_ = declare_parameter("keyframe_min_inlier_ratio", 0.55);
    deskew_ = declare_parameter("deskew", true);
    // rplidar_ros puts the newest beam at index 0 (the C1 spins clockwise)
    index_reversed_ = declare_parameter("scan_index_time_reversed", true);
    vel_std_floor_ = declare_parameter("velocity_std_floor", 0.015);
    yaw_rate_std_floor_ = declare_parameter("yaw_rate_std_floor", 0.01);
    cov_scale_ = declare_parameter("covariance_scale", 4.0);
    debug_ = declare_parameter("debug", false);
    use_cmd_ = declare_parameter("use_command_prior", true);
    // physically impossible for this car: a match implying more is wrong
    max_speed_ = declare_parameter("max_speed", 1.0);
    max_yaw_rate_ = declare_parameter("max_yaw_rate", 4.0);
    // below this inlier ratio a match is retried from other starting guesses
    retry_inlier_ratio_ = declare_parameter("retry_inlier_ratio", 0.85);
    // a match this good is trusted even when it implies an impossible jump
    trust_inlier_ratio_ = declare_parameter("trust_inlier_ratio", 0.88);
    trust_rmse_ = declare_parameter("trust_rmse", 0.025);
    params_.max_iterations = declare_parameter("icp_max_iterations", 30);
    params_.max_corr_start = declare_parameter("icp_max_corr_start", 0.30);
    params_.max_corr_end = declare_parameter("icp_max_corr_end", 0.08);
    params_.huber = declare_parameter("icp_huber", 0.03);
    params_.min_inlier_ratio = declare_parameter("icp_min_inlier_ratio", 0.35);
    params_.max_rmse = declare_parameter("icp_max_rmse", 0.06);
    params_.degeneracy_ratio = declare_parameter("icp_degeneracy_ratio", 0.04);
    const bool publish_tf = declare_parameter("publish_tf", false);
    const double predict_rate = declare_parameter("predict_rate", 50.0);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    pub_ = create_publisher<nav_msgs::msg::Odometry>("odom_laser", 10);
    if (publish_tf) {
      tf_pub_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
      filtered_pub_ = create_publisher<nav_msgs::msg::Odometry>("odometry/filtered", 10);
      // A scan's pose is known ~0.1-0.2 s after its stamp, but sonar pings,
      // drop events and Nav2 ask TF for "now"; fill the gap like an EKF would.
      predict_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / predict_rate), [this]() {publishPredicted();});
    }
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu/data", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(input_mutex_);
        gyro_.add(rclcpp::Time(m->header.stamp).seconds(), m->angular_velocity.z);
      });
    cmd_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "base/odom_cmd", 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(input_mutex_);
        cmd_.add(rclcpp::Time(m->header.stamp).seconds(),
          Rates{m->twist.twist.linear.x, m->twist.twist.angular.z});
      });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {onScan(*m);});
  }

private:
  // What the gyro and the applied command say about [t0, t1].
  struct Inputs
  {
    std::optional<Rates> cmd;
    std::optional<double> gyro;
  };

  Inputs inputsOver(double t0, double t1)
  {
    std::lock_guard<std::mutex> lk(input_mutex_);
    Inputs in;
    if (use_cmd_) {in.cmd = cmd_.mean(t0, t1, 0.06);}
    in.gyro = gyro_.mean(t0, t1, 0.05);
    return in;
  }

  bool lookupExtrinsic(const std::string & laser_frame)
  {
    try {
      const auto tf = tf_buffer_->lookupTransform(base_frame_, laser_frame, tf2::TimePointZero);
      base_T_laser_ = {tf.transform.translation.x, tf.transform.translation.y,
        yawOf(tf.transform.rotation)};
      have_extrinsic_ = true;
      RCLCPP_INFO(get_logger(), "lidar at (%.3f, %.3f, yaw %.2f) in %s", base_T_laser_.x,
        base_T_laser_.y, base_T_laser_.th, base_frame_.c_str());
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for TF %s -> %s: %s",
        base_frame_.c_str(), laser_frame.c_str(), e.what());
    }
    return have_extrinsic_;
  }

  // Scan to points in the base frame at the scan's stamp, deskewed with the
  // predicted motion (no sideways velocity: wheels don't slide sideways).
  Points toPoints(const sensor_msgs::msg::LaserScan & scan, const Rates & motion)
  {
    Points pts;
    pts.reserve(scan.ranges.size());
    const size_t n = scan.ranges.size();
    std::unordered_map<int64_t, char> voxels;
    for (size_t i = 0; i < n; ++i) {
      const double r = scan.ranges[i];
      if (!std::isfinite(r) || r < std::max<double>(range_min_, scan.range_min) ||
        r > std::min<double>(range_max_, scan.range_max))
      {
        continue;
      }
      const double a = scan.angle_min + i * scan.angle_increment;
      Eigen::Vector2d p = base_T_laser_.apply({r * std::cos(a), r * std::sin(a)});
      if (deskew_) {
        // this beam was measured tau after the stamp; move it back to the stamp
        const double tau = (index_reversed_ ? (n - 1 - i) : i) * scan.time_increment;
        p = Pose2{motion.v * tau, 0.0, motion.w * tau}.apply(p);
      }
      if (voxel_ > 0.0) {
        const int64_t k = (static_cast<int64_t>(std::floor(p.x() / voxel_)) << 32) ^
          (static_cast<int64_t>(std::floor(p.y() / voxel_)) & 0xffffffffLL);
        if (!voxels.emplace(k, 1).second) {continue;}
      }
      pts.push_back(p);
    }
    return pts;
  }

  void newKeyframe(const Points & pts)
  {
    kf_.build(pts, params_.max_corr_start, 0.10);
    world_T_kf_ = compose(world_T_kf_, kf_T_cur_);
    kf_T_cur_ = Pose2{};
  }

  // Match against the keyframe from the guess; if the match is mediocre (a
  // local minimum from a poor guess is likely without a gyro), retry from
  // "no motion" and from plain smoothed velocity and keep the best.
  IcpResult match(const Points & pts, const Pose2 & guess, double dt)
  {
    IcpResult r = align(kf_, pts, guess, params_);
    if (r.ok && r.inlier_ratio >= retry_inlier_ratio_) {return r;}
    const Rates & v = prior_.rates();
    for (const Pose2 & start : {kf_T_cur_, compose(kf_T_cur_, Pose2{v.v * dt, 0.0, v.w * dt})}) {
      IcpResult alt = align(kf_, pts, start, params_);
      if (alt.ok && (!r.ok || alt.inlier_ratio > r.inlier_ratio + 0.02)) {r = alt;}
    }
    return r;
  }

  // Reject a match implying an impossible speed, unless it is excellent: the
  // pose is relative to the keyframe, so a near-perfect match is right even
  // if the previous estimate (the speed's reference) was the wrong one.
  bool plausible(const IcpResult & r, double dt) const
  {
    const Pose2 step = compose(inverse(kf_T_cur_), r.pose);
    const bool possible = std::hypot(step.x, step.y) / dt <= max_speed_ &&
      std::abs(step.th) / dt <= max_yaw_rate_;
    return possible || (r.inlier_ratio >= trust_inlier_ratio_ && r.rmse <= trust_rmse_);
  }

  void onScan(const sensor_msgs::msg::LaserScan & scan)
  {
    if (!have_extrinsic_ && !lookupExtrinsic(scan.header.frame_id)) {return;}
    const double t = rclcpp::Time(scan.header.stamp).seconds();
    const double scan_time = scan.scan_time > 0 ? scan.scan_time :
      scan.time_increment * scan.ranges.size();

    const Inputs during_scan = inputsOver(t, t + scan_time);
    const Points pts = toPoints(scan, prior_.predict(during_scan.cmd, during_scan.gyro));
    if (pts.size() < 30) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "only %zu usable points", pts.size());
      return;
    }
    if (kf_.empty()) {
      newKeyframe(pts);
      last_t_ = t;
      return;
    }
    const double dt = t - last_t_;
    if (dt > 0.0 && dt < 0.02) {return;}  // duplicate or reordered scan
    if (dt <= 0.0 || dt > 1.0) {
      // gap in the data: restart from here rather than trust a huge prediction
      RCLCPP_WARN(get_logger(), "scan gap of %.2f s, new keyframe", dt);
      newKeyframe(pts);
      last_t_ = t;
      return;
    }

    const Inputs between = inputsOver(last_t_, t);
    const Rates predicted = prior_.predict(between.cmd, between.gyro);
    const Pose2 guess = compose(kf_T_cur_, Pose2{predicted.v * dt, 0.0, predicted.w * dt});
    IcpResult r = match(pts, guess, dt);
    if (r.ok && !plausible(r, dt)) {r.ok = false;}
    if (!r.ok) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "scan match rejected (inliers %.0f%%, rmse %.3f m); using the prediction",
        100.0 * r.inlier_ratio, r.rmse);
    }
    if (debug_) {
      RCLCPP_INFO(get_logger(),
        "dt %.3f pts %zu kf %zu | guess (%.3f %.3f %.3f) -> (%.3f %.3f %.3f) ok %d inl %.2f "
        "rmse %.4f deg %d it %d | w_pred %.3f gyro %d", dt, pts.size(), kf_.validCount(),
        guess.x, guess.y, guess.th, r.pose.x, r.pose.y, r.pose.th, r.ok, r.inlier_ratio, r.rmse,
        r.degenerate, r.iterations, predicted.w, between.gyro.has_value());
    }

    const Pose2 kf_T_new = r.ok ? r.pose : guess;
    const Pose2 step = compose(inverse(kf_T_cur_), kf_T_new);
    // clamped: a match correcting an earlier bad one moves the pose, not the robot
    const Pose2 vel{std::clamp(step.x / dt, -max_speed_, max_speed_),
      std::clamp(step.y / dt, -max_speed_, max_speed_),
      std::clamp(step.th / dt, -max_yaw_rate_, max_yaw_rate_)};
    prior_.update(r.ok ? std::optional<Rates>(Rates{vel.x, vel.th}) : std::nullopt,
      between.cmd, between.gyro);
    kf_T_cur_ = kf_T_new;
    last_t_ = t;
    publish(scan.header.stamp, compose(world_T_kf_, kf_T_cur_), vel, r, dt);

    const bool far = std::hypot(kf_T_cur_.x, kf_T_cur_.y) > kf_dist_ ||
      std::abs(kf_T_cur_.th) > kf_angle_;
    if (far || r.inlier_ratio < kf_min_ratio_ || !r.ok) {newKeyframe(pts);}
  }

  void sendTransform(const rclcpp::Time & stamp, const Pose2 & pose)
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = odom_frame_;
    tf.child_frame_id = base_frame_;
    tf.transform.translation.x = pose.x;
    tf.transform.translation.y = pose.y;
    tf.transform.rotation.z = std::sin(pose.th / 2);
    tf.transform.rotation.w = std::cos(pose.th / 2);
    tf_pub_->sendTransform(tf);
  }

  // The last scan's pose carried forward to now with the smoothed rates.
  void publishPredicted()
  {
    std::lock_guard<std::mutex> lk(pose_mutex_);
    if (!last_pose_) {return;}
    const rclcpp::Time now = this->now();
    const double tau = (now - last_pose_stamp_).seconds();
    if (tau <= 0.0 || tau > 0.5) {return;}  // no news for a while: don't invent motion
    sendTransform(now, compose(*last_pose_, Pose2{last_rates_.v * tau, 0.0, last_rates_.w * tau}));
  }

  void publish(
    const rclcpp::Time & stamp, const Pose2 & pose, const Pose2 & vel, const IcpResult & r,
    double dt)
  {
    nav_msgs::msg::Odometry o;
    o.header.stamp = stamp;
    o.header.frame_id = odom_frame_;
    o.child_frame_id = base_frame_;
    o.pose.pose.position.x = pose.x;
    o.pose.pose.position.y = pose.y;
    o.pose.pose.orientation.z = std::sin(pose.th / 2);
    o.pose.pose.orientation.w = std::cos(pose.th / 2);
    o.twist.twist.linear.x = vel.x;
    o.twist.twist.linear.y = vel.y;
    o.twist.twist.angular.z = vel.th;

    // Velocity covariance from the match: Hessian-based ICP covariance is
    // optimistic, hence the scale and the floors.
    const Eigen::Matrix3d C = r.ok ? Eigen::Matrix3d(r.cov * cov_scale_) :
      Eigen::Matrix3d::Identity();
    const double c = std::cos(kf_T_cur_.th), s = std::sin(kf_T_cur_.th);
    Eigen::Matrix2d R;
    R << c, -s, s, c;
    const Eigen::Matrix2d Ct = R.transpose() * C.topLeftCorner<2, 2>() * R / (dt * dt);
    const double vf2 = vel_std_floor_ * vel_std_floor_;
    const double wf2 = yaw_rate_std_floor_ * yaw_rate_std_floor_;
    auto & tc = o.twist.covariance;
    tc.fill(0.0);
    tc[0] = std::max(Ct(0, 0), vf2);
    tc[1] = tc[6] = Ct(0, 1);
    tc[7] = std::max(Ct(1, 1), vf2);
    tc[14] = tc[21] = tc[28] = 1e3;
    tc[35] = std::max(C(2, 2) / (dt * dt), wf2);
    auto & pc = o.pose.covariance;
    pc.fill(0.0);
    pc[0] = pc[7] = std::max(C(0, 0), 1e-4);
    pc[14] = pc[21] = pc[28] = 1e3;
    pc[35] = std::max(C(2, 2), 1e-4);
    pub_->publish(o);

    if (tf_pub_) {
      {
        std::lock_guard<std::mutex> lk(pose_mutex_);
        last_pose_ = pose;
        last_pose_stamp_ = stamp;
        last_rates_ = prior_.rates();
      }
      filtered_pub_->publish(o);
      sendTransform(stamp, pose);
    }
  }

  // parameters
  std::string base_frame_, odom_frame_;
  double range_min_, range_max_, voxel_, kf_dist_, kf_angle_, kf_min_ratio_;
  bool deskew_, index_reversed_;
  double vel_std_floor_, yaw_rate_std_floor_, cov_scale_;
  bool debug_, use_cmd_;
  double max_speed_, max_yaw_rate_;
  double retry_inlier_ratio_, trust_inlier_ratio_, trust_rmse_;
  IcpParams params_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_pub_;  // only with publish_tf
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_, filtered_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr predict_timer_;

  // inputs arrive on their own callbacks
  std::mutex input_mutex_;
  SampleWindow<double> gyro_;  // yaw rate, if the robot has an IMU
  SampleWindow<Rates> cmd_;    // what the applied PWM should do (base/odom_cmd)

  // scan matching state (scan callback only)
  bool have_extrinsic_{false};
  Pose2 base_T_laser_;
  Keyframe kf_;
  Pose2 world_T_kf_, kf_T_cur_;
  MotionPrior prior_;
  double last_t_{0.0};

  // for the predicted transform (timer)
  std::mutex pose_mutex_;
  std::optional<Pose2> last_pose_;
  rclcpp::Time last_pose_stamp_;
  Rates last_rates_;
};

}  // namespace scout_odometry

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scout_odometry::LaserOdometryNode>());
  rclcpp::shutdown();
  return 0;
}
