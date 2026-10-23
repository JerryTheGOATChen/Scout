#include "scout_hazards/hazard_layer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "pluginlib/class_list_macros.hpp"
#include "scout_hazards/hazard_types.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_ros/buffer.h"

namespace scout_hazards
{

void HazardLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {throw std::runtime_error("HazardLayer: node expired");}
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("topic", rclcpp::ParameterValue(std::string("/hazards/cloud")));
  declareParameter("types", rclcpp::ParameterValue(std::vector<int64_t>{0, 1, 2, 3}));
  std::string topic;
  std::vector<int64_t> types;
  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".topic", topic);
  node->get_parameter(name_ + ".types", types);
  type_enabled_.assign(HAZARD_TYPE_COUNT, 0);
  for (auto t : types) {
    if (t >= 0 && t < HAZARD_TYPE_COUNT) {type_enabled_[t] = 1;}
  }
  rclcpp::QoS qos(1);
  qos.transient_local().reliable();
  rclcpp::SubscriptionOptions opts;
  opts.callback_group = callback_group_;  // the costmap's own executor thread
  sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    topic, qos, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {onCloud(m);}, opts);
  current_ = true;
  RCLCPP_INFO(logger_, "HazardLayer %s listening on %s", name_.c_str(), topic.c_str());
}

void HazardLayer::onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
{
  std::vector<P> pts;
  pts.reserve(msg->width * msg->height);
  bool has_type = false;
  for (const auto & f : msg->fields) {has_type = has_type || f.name == "type";}
  sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x"), iy(*msg, "y");
  if (has_type) {
    sensor_msgs::PointCloud2ConstIterator<float> it(*msg, "type");
    for (; ix != ix.end(); ++ix, ++iy, ++it) {
      const int t = static_cast<int>(std::lround(*it));
      if (t >= 0 && t < HAZARD_TYPE_COUNT && type_enabled_[t]) {
        pts.push_back({*ix, *iy, static_cast<uint8_t>(t)});
      }
    }
  } else {
    for (; ix != ix.end(); ++ix, ++iy) {pts.push_back({*ix, *iy, HAZARD_SONAR});}
  }
  std::lock_guard<std::mutex> lk(mutex_);
  points_.swap(pts);
  cloud_frame_ = msg->header.frame_id;
  changed_ = true;
}

void HazardLayer::updateBounds(
  double, double, double, double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {return;}
  std::lock_guard<std::mutex> lk(mutex_);
  if (cloud_frame_.empty()) {return;}

  const std::string global = layered_costmap_->getGlobalFrameID();
  double tx = 0.0, ty = 0.0, tyaw = 0.0;
  if (global != cloud_frame_) {
    try {
      auto tf = tf_->lookupTransform(global, cloud_frame_, tf2::TimePointZero);
      tx = tf.transform.translation.x;
      ty = tf.transform.translation.y;
      const auto & q = tf.transform.rotation;
      tyaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 5000, "HazardLayer: no transform %s -> %s: %s",
        cloud_frame_.c_str(), global.c_str(), e.what());
      return;
    }
  }
  // Redraw when the list changed or SLAM moved map relative to odom.
  const bool moved = std::abs(tx - last_tx_) > 0.01 || std::abs(ty - last_ty_) > 0.01 ||
    std::abs(tyaw - last_tyaw_) > 0.005;
  if (!changed_ && !moved && !layered_costmap_->isRolling()) {return;}

  double mnx = std::numeric_limits<double>::max(), mny = mnx;
  double mxx = std::numeric_limits<double>::lowest(), mxy = mxx;
  auto grow = [&](double x, double y) {
      mnx = std::min(mnx, x);
      mny = std::min(mny, y);
      mxx = std::max(mxx, x);
      mxy = std::max(mxy, y);
    };
  if (changed_ || moved) {
    for (const auto & d : drawn_) {grow(d.first, d.second);}  // erase the old drawing
    drawn_.clear();
    const double c = std::cos(tyaw), s = std::sin(tyaw);
    for (const auto & p : points_) {
      drawn_.emplace_back(tx + c * p.x - s * p.y, ty + s * p.x + c * p.y);
    }
    last_tx_ = tx;
    last_ty_ = ty;
    last_tyaw_ = tyaw;
    changed_ = false;
  }
  for (const auto & d : drawn_) {grow(d.first, d.second);}
  if (mnx > mxx) {return;}
  const double pad = layered_costmap_->getCostmap()->getResolution();
  *min_x = std::min(*min_x, mnx - pad);
  *min_y = std::min(*min_y, mny - pad);
  *max_x = std::max(*max_x, mxx + pad);
  *max_y = std::max(*max_y, mxy + pad);
}

void HazardLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {return;}
  std::lock_guard<std::mutex> lk(mutex_);
  for (const auto & d : drawn_) {
    unsigned int mx, my;
    if (!master.worldToMap(d.first, d.second, mx, my)) {continue;}
    const int i = static_cast<int>(mx), j = static_cast<int>(my);
    if (i < min_i || i >= max_i || j < min_j || j >= max_j) {continue;}
    master.setCost(mx, my, cost_);
  }
}

}  // namespace scout_hazards

PLUGINLIB_EXPORT_CLASS(scout_hazards::HazardLayer, nav2_costmap_2d::Layer)
