// Nav2 costmap layer that makes remembered hazards lethal.
//
// The obstacle layer can't hold these: the lidar looks over a stairwell and
// through glass, and would "clear" them on the next scan. This layer takes the
// hazard mapper's point list (/hazards/cloud, map frame) and writes every
// point as LETHAL, every update, in whatever frame the costmap uses. Put it
// before the inflation layer so hazards get inflated like walls.
#ifndef SCOUT_HAZARDS__HAZARD_LAYER_HPP_
#define SCOUT_HAZARDS__HAZARD_LAYER_HPP_

#include <mutex>
#include <string>
#include <vector>

#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace scout_hazards
{

class HazardLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y,
    double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i,
    int max_j) override;
  void reset() override {}
  bool isClearable() override {return false;}  // "clear costmap" must not forget a stairwell

private:
  struct P {double x, y; uint8_t type;};
  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg);

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  std::mutex mutex_;
  std::vector<P> points_;         // as received, in cloud_frame_
  std::string cloud_frame_;
  bool changed_{false};
  std::vector<uint8_t> type_enabled_;
  std::vector<std::pair<double, double>> drawn_;  // last transformed points, costmap frame
  unsigned char cost_{nav2_costmap_2d::LETHAL_OBSTACLE};
  double last_tx_{0.0}, last_ty_{0.0}, last_tyaw_{0.0};
};

}  // namespace scout_hazards

#endif  // SCOUT_HAZARDS__HAZARD_LAYER_HPP_
