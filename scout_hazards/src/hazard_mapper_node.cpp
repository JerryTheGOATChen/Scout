// Hazard mapper: remembers what the lidar can't see, in the map frame.
//
//  - Drop-offs and tape (from the safety supervisor's DropEvents): a line of
//    hazard points across the robot's path just past the sensors that fired.
//  - Glass and low obstacles: every sonar return is checked against the
//    latest lidar scan over the whole sonar cone. If the lidar sees farther
//    than the sonar's echo, the sonar found something the lidar can't (glass,
//    or an object below the scan plane). Repeated returns build evidence in a
//    grid; enough evidence makes a hazard, and returns that pass through a
//    cell take it away again (a foot that moved).
//
// Publishes /hazards/cloud (PointCloud2 x, y, z, type; latched) for the
// costmap HazardLayer, and /hazards/markers for viewing.
// Services: ~/save (scout_interfaces/SaveTo), ~/clear (std_srvs/Trigger).
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "scout_hazards/hazard_map.hpp"
#include "scout_hazards/hazard_types.hpp"
#include "scout_interfaces/msg/drop_event.hpp"
#include "scout_interfaces/srv/save_to.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace scout_hazards
{

namespace
{
struct Xform
{
  double x{0}, y{0}, yaw{0};
  void apply(double px, double py, double & ox, double & oy) const
  {
    const double c = std::cos(yaw), s = std::sin(yaw);
    ox = x + c * px - s * py;
    oy = y + s * px + c * py;
  }
};

Xform toXform(const geometry_msgs::msg::TransformStamped & tf)
{
  const auto & q = tf.transform.rotation;
  return {tf.transform.translation.x, tf.transform.translation.y,
    std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
}

bool pointInPolygon(double x, double y, const std::vector<geometry_msgs::msg::Point32> & poly)
{
  bool inside = false;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const double xi = poly[i].x, yi = poly[i].y, xj = poly[j].x, yj = poly[j].y;
    if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) {inside = !inside;}
  }
  return inside;
}
}  // namespace

class HazardMapperNode : public rclcpp::Node
{
public:
  HazardMapperNode()
  : Node("hazard_mapper")
  {
    map_frame_ = declare_parameter("map_frame", "map");
    base_frame_ = declare_parameter("base_frame", "base_footprint");
    ir_frames_ = declare_parameter(
      "ir_frames", std::vector<std::string>{
        "ir_left_link", "ir_middle_link", "ir_right_link", "ir_corner_left_link",
        "ir_corner_right_link"});
    const double res = declare_parameter("resolution", 0.025);
    mark_half_width_ = declare_parameter("drop_mark_half_width", 0.16);
    edge_offset_ = declare_parameter("drop_edge_offset", 0.05);
    rows_ = declare_parameter("drop_mark_rows", 3);
    sonar_enabled_ = declare_parameter("sonar_enabled", true);
    sonar_min_ = declare_parameter("sonar_min_range", 0.05);
    sonar_max_ = declare_parameter("sonar_max_range", 1.0);
    miss_range_ = declare_parameter("sonar_miss_range", 0.8);
    agree_margin_ = declare_parameter("lidar_agree_margin", 0.15);
    cone_margin_ = declare_parameter("sonar_cone_margin_deg", 4.0) * M_PI / 180.0;
    scan_max_age_ = declare_parameter("scan_max_age", 0.25);
    SonarEvidenceParams sp;
    sp.cell = declare_parameter("sonar_cell", 0.05);
    sp.hit = declare_parameter("sonar_hit", 1.0);
    sp.miss = declare_parameter("sonar_miss", 0.35);
    sp.promote = declare_parameter("sonar_promote", 3.0);
    sp.demote = declare_parameter("sonar_demote", 0.8);
    map_ = HazardMap(res, sp);
    const std::string load = declare_parameter("load_file", "");
    if (!load.empty()) {loadFile(load);}

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    rclcpp::QoS latched(1);
    latched.transient_local().reliable();
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("hazards/cloud", latched);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("hazards/markers", latched);

    drop_sub_ = create_subscription<scout_interfaces::msg::DropEvent>(
      "safety/drop_events", 10,
      [this](scout_interfaces::msg::DropEvent::ConstSharedPtr m) {onDrop(*m);});
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {scan_ = m;});
    range_sub_ = create_subscription<sensor_msgs::msg::Range>(
      "sonar/range", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Range::ConstSharedPtr m) {onRange(*m);});
    dock_sub_ = create_subscription<geometry_msgs::msg::PolygonStamped>(
      "dock/zone", latched,
      [this](geometry_msgs::msg::PolygonStamped::ConstSharedPtr m) {dock_zone_ = m;});
    save_srv_ = create_service<scout_interfaces::srv::SaveTo>(
      "~/save", [this](
        const std::shared_ptr<scout_interfaces::srv::SaveTo::Request> req,
        std::shared_ptr<scout_interfaces::srv::SaveTo::Response> res) {onSave(*req, *res);});
    clear_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/clear", [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        map_.clear();
        publish();
        res->success = true;
        res->message = "cleared";
      });
    timer_ = create_wall_timer(std::chrono::seconds(2), [this]() {publish();});
    publish();
  }

private:
  bool lookup(const std::string & target, const std::string & source, const rclcpp::Time & t,
    Xform & out, double timeout = 0.1)
  {
    try {
      out = toXform(tf_buffer_->lookupTransform(
          target, source, t, rclcpp::Duration::from_seconds(timeout)));
      return true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "TF %s <- %s: %s",
        target.c_str(), source.c_str(), e.what());
      return false;
    }
  }

  void onDrop(const scout_interfaces::msg::DropEvent & ev)
  {
    using DE = scout_interfaces::msg::DropEvent;
    if (ev.kind == DE::LIFTED) {return;}
    const uint8_t type = ev.kind == DE::CLIFF ? HAZARD_CLIFF :
      (ev.kind == DE::TAPE ? HAZARD_TAPE : HAZARD_BOUNDARY);
    const rclcpp::Time t(ev.header.stamp);
    Xform base;
    if (!lookup(map_frame_, base_frame_, t, base, 0.2)) {return;}
    double sx = 0, sy = 0;
    int n = 0;
    for (size_t i = 0; i < ev.sensors.size() && i < ir_frames_.size(); ++i) {
      if (!ev.sensors[i]) {continue;}
      Xform s;
      if (!lookup(map_frame_, ir_frames_[i], t, s, 0.2)) {continue;}
      sx += s.x;
      sy += s.y;
      ++n;
    }
    if (n == 0) {return;}
    sx /= n;
    sy /= n;
    if (dock_zone_ && pointInPolygon(sx, sy, dock_zone_->polygon.points)) {
      RCLCPP_INFO(get_logger(), "line sensors over the dock strip: not a hazard");
      return;
    }
    // The floor ends just past the sensors, across the direction of travel.
    const double fx = std::cos(base.yaw), fy = std::sin(base.yaw);
    const size_t added = map_.addLine(
      sx + edge_offset_ * fx, sy + edge_offset_ * fy, -fy, fx, mark_half_width_, type, rows_,
      fx, fy);
    RCLCPP_WARN(
      get_logger(), "%s at (%.2f, %.2f): %zu new hazard cells (%zu total)", hazardName(type), sx,
      sy, added, map_.size());
    publish();
  }

  void onRange(const sensor_msgs::msg::Range & r)
  {
    if (!sonar_enabled_) {return;}
    const rclcpp::Time t(r.header.stamp);
    Xform sonar;
    if (!lookup(map_frame_, r.header.frame_id, t, sonar, 0.05)) {return;}
    const double c = std::cos(sonar.yaw), s = std::sin(sonar.yaw);
    // no echo arrives as +inf or as exactly max_range (base_bridge default)
    const bool echo = std::isfinite(r.range) && r.range < r.max_range - 1e-3;

    // Free space along the beam center, up to the echo. No echo proves
    // nothing: glass seen at an angle reflects the sound away.
    if (echo) {
      for (double d = 0.10; d < std::min(r.range - 0.08, miss_range_); d += 0.04) {
        map_.sonarMiss(sonar.x + d * c, sonar.y + d * s);
      }
    }
    if (echo && r.range >= sonar_min_ && r.range <= sonar_max_ && lidarMissed(r, sonar, t)) {
      // Spread the hit across the beam: the echo came from somewhere on this arc.
      const double half = r.field_of_view / 2.0;
      static const double kw[5] = {0.4, 0.8, 1.0, 0.8, 0.4};
      for (int k = -2; k <= 2; ++k) {
        const double a = sonar.yaw + k * half / 2.0;
        map_.sonarHit(sonar.x + r.range * std::cos(a), sonar.y + r.range * std::sin(a), kw[k + 2]);
      }
    }
    if (map_.updateSonar()) {
      RCLCPP_WARN(
        get_logger(), "sonar sees %zu cells the lidar can't (glass / low obstacles)",
        map_.count(HAZARD_SONAR));
      publish();
    }
  }

  // True if the lidar sees farther than the sonar's echo everywhere in the cone.
  bool lidarMissed(const sensor_msgs::msg::Range & r, const Xform & sonar, const rclcpp::Time & t)
  {
    auto scan = scan_;
    if (!scan) {return false;}
    const rclcpp::Time ts(scan->header.stamp);
    if (std::abs((t - ts).seconds()) > scan_max_age_) {return false;}
    Xform laser;  // map <- laser at the scan time
    if (!lookup(map_frame_, scan->header.frame_id, ts, laser, 0.05)) {return false;}
    // echo point, in the laser frame
    const double px = sonar.x + r.range * std::cos(sonar.yaw);
    const double py = sonar.y + r.range * std::sin(sonar.yaw);
    const double dx = px - laser.x, dy = py - laser.y;
    const double cl = std::cos(-laser.yaw), sl = std::sin(-laser.yaw);
    const double lx = cl * dx - sl * dy, ly = sl * dx + cl * dy;
    const double d = std::hypot(lx, ly);
    const double bearing = std::atan2(ly, lx);
    // the cone as seen from the lidar: wider when the echo is close
    const double half = std::atan2(r.range * std::tan(r.field_of_view / 2.0), std::max(d, 0.05)) +
      cone_margin_;
    double min_r = std::numeric_limits<double>::infinity();
    const int n = static_cast<int>(scan->ranges.size());
    for (int i = 0; i < n; ++i) {
      const double a = scan->angle_min + i * scan->angle_increment;
      if (std::abs(std::remainder(a - bearing, 2.0 * M_PI)) > half) {continue;}
      const double v = scan->ranges[i];
      if (std::isfinite(v) && v >= scan->range_min) {min_r = std::min(min_r, v);}
    }
    return min_r > d + agree_margin_;
  }

  void publish()
  {
    const auto hz = map_.all();
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = map_frame_;
    cloud.header.stamp = now();
    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
      sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "type", 1, sensor_msgs::msg::PointField::FLOAT32);
    mod.resize(hz.size());
    sensor_msgs::PointCloud2Iterator<float> ix(cloud, "x"), iy(cloud, "y"), iz(cloud, "z"),
    it(cloud, "type");
    for (const auto & h : hz) {
      *ix = h.x; *iy = h.y; *iz = 0.0f; *it = h.type;
      ++ix; ++iy; ++iz; ++it;
    }
    cloud_pub_->publish(cloud);

    visualization_msgs::msg::MarkerArray arr;
    static const float colors[HAZARD_TYPE_COUNT][3] = {
      {0.9f, 0.1f, 0.1f}, {1.0f, 0.55f, 0.0f}, {0.85f, 0.2f, 0.6f}, {0.2f, 0.5f, 1.0f}};
    for (int t = 0; t < HAZARD_TYPE_COUNT; ++t) {
      visualization_msgs::msg::Marker m;
      m.header = cloud.header;
      m.ns = hazardName(t);
      m.id = t;
      m.type = visualization_msgs::msg::Marker::CUBE_LIST;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.orientation.w = 1.0;
      m.scale.x = m.scale.y = (t == HAZARD_SONAR) ? 0.05 : 0.025;
      m.scale.z = 0.02;
      m.color.r = colors[t][0];
      m.color.g = colors[t][1];
      m.color.b = colors[t][2];
      m.color.a = 0.9f;
      for (const auto & h : hz) {
        if (h.type != t) {continue;}
        geometry_msgs::msg::Point p;
        p.x = h.x;
        p.y = h.y;
        p.z = 0.01;
        m.points.push_back(p);
      }
      if (m.points.empty()) {m.action = visualization_msgs::msg::Marker::DELETE;}
      arr.markers.push_back(m);
    }
    marker_pub_->publish(arr);
  }

  void onSave(
    const scout_interfaces::srv::SaveTo::Request & req,
    scout_interfaces::srv::SaveTo::Response & res)
  {
    try {
      std::filesystem::create_directories(req.directory);
      const std::string path = (std::filesystem::path(req.directory) / "hazards.yaml").string();
      std::ofstream f(path);
      f << map_.toYaml(map_frame_);
      res.success = f.good();
      res.path = path;
      res.message = std::to_string(map_.size()) + " hazard cells";
    } catch (const std::exception & e) {
      res.success = false;
      res.message = e.what();
    }
  }

  void loadFile(const std::string & path)
  {
    std::ifstream f(path);
    std::stringstream ss;
    ss << f.rdbuf();
    if (!f || !map_.fromYaml(ss.str())) {
      RCLCPP_ERROR(get_logger(), "could not load hazards from %s", path.c_str());
      return;
    }
    RCLCPP_INFO(get_logger(), "loaded %zu hazard cells from %s", map_.size(), path.c_str());
  }

  std::string map_frame_, base_frame_;
  std::vector<std::string> ir_frames_;
  double mark_half_width_, edge_offset_;
  int rows_;
  bool sonar_enabled_;
  double sonar_min_, sonar_max_, miss_range_, agree_margin_, cone_margin_, scan_max_age_;
  HazardMap map_;
  geometry_msgs::msg::PolygonStamped::ConstSharedPtr dock_zone_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<scout_interfaces::msg::DropEvent>::SharedPtr drop_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr dock_sub_;
  rclcpp::Service<scout_interfaces::srv::SaveTo>::SharedPtr save_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace scout_hazards

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scout_hazards::HazardMapperNode>());
  rclcpp::shutdown();
  return 0;
}
