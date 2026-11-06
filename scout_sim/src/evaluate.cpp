// Scores a simulated mission against the ground truth.
//
//   ros2 run scout_sim evaluate --ros-args -p use_sim_time:=true
//       -p world_file:=<world.yaml> -p out:=result.yaml
//
// Runs until the mission reports DONE/FAILED (or max_seconds), then writes:
//   localization  SLAM's pose vs the true pose (map frame), mean / p95 / max
//   coverage      share of the true floor that ended up known-free in /map
//   hazards       each real hazard (drop-off, glass, low obstacle, tape): found or not,
//                 plus hazard cells far from any real hazard (false alarms)
//   safety        collisions and falls
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "scout_interfaces/msg/mission_status.hpp"
#include "scout_sim/world.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace scout_sim
{

namespace
{

double mono()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

YAML::Node num(double v, int digits)
{
  if (!std::isfinite(v)) {return YAML::Node(".nan");}
  char b[48];
  std::snprintf(b, sizeof(b), "%.*f", digits, v);
  std::string s = b;
  while (s.find('.') != std::string::npos && s.back() == '0') {s.pop_back();}
  if (s.back() == '.') {s += '0';}
  return YAML::Node(s);
}

// numpy's default (linear) percentile
double percentile(std::vector<double> v, double p)
{
  if (v.empty()) {return std::numeric_limits<double>::quiet_NaN();}
  std::sort(v.begin(), v.end());
  const double idx = p / 100.0 * (v.size() - 1);
  const size_t lo = static_cast<size_t>(std::floor(idx));
  const size_t hi = std::min(lo + 1, v.size() - 1);
  return v[lo] + (idx - lo) * (v[hi] - v[lo]);
}

std::vector<Segment> segList(const std::vector<Polygon> & polys, bool closed = true)
{
  std::vector<Segment> out;
  for (const auto & poly : polys) {
    const size_t n = poly.size();
    for (size_t i = 0; i < (closed ? n : n - 1); ++i) {
      out.push_back({poly[i].x, poly[i].y, poly[(i + 1) % n].x, poly[(i + 1) % n].y});
    }
  }
  return out;
}

double minDist(double x, double y, const std::vector<Segment> & segs)
{
  double d = std::numeric_limits<double>::infinity();
  for (const auto & s : segs) {d = std::min(d, distPointSegment(x, y, s));}
  return d;
}

struct Hazard
{
  double x, y;
  int type;
};

struct TruthSample
{
  int64_t stamp_ns;
  double x, y, yaw;
};

}  // namespace

class Evaluate : public rclcpp::Node
{
public:
  Evaluate()
  : Node("evaluate")
  {
    world_ = std::make_unique<World>(declare_parameter("world_file", ""));
    out_ = declare_parameter("out", "result.yaml");
    max_s_ = declare_parameter("max_seconds", 1800.0);
    found_radius_ = declare_parameter("found_radius", 0.20);
    false_radius_ = declare_parameter("false_alarm_radius", 0.30);
    // optional CSV of every sample: sim time, position error, heading error, truth pose
    const std::string trace = declare_parameter("trace", "");
    if (!trace.empty()) {
      trace_.open(trace);
      trace_ << "t,err_m,yaw_err_deg,true_x,true_y,true_yaw_deg\n";
    }
    start_ = {world_->start[0], world_->start[1], world_->start[2] * M_PI / 180.0};
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    const auto latched = rclcpp::QoS(1).transient_local();
    subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
        "sim/ground_truth", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          const auto & q = m->pose.pose.orientation;
          truth_ = std::array<double, 3>{m->pose.pose.position.x, m->pose.pose.position.y,
            std::atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)};
          const int64_t t = static_cast<int64_t>(m->header.stamp.sec) * 1000000000 +
          m->header.stamp.nanosec;
          truth_hist_.push_back({t, (*truth_)[0], (*truth_)[1], (*truth_)[2]});
          if (truth_hist_.size() > 200) {truth_hist_.pop_front();}  // 10 s at 20 Hz
        }));
    subs_.push_back(create_subscription<std_msgs::msg::String>(
        "sim/stats", latched, [this](std_msgs::msg::String::ConstSharedPtr m) {
          try {
            stats_ = YAML::Load(m->data);  // JSON is YAML
          } catch (const YAML::Exception &) {
          }
        }));
    subs_.push_back(create_subscription<nav_msgs::msg::OccupancyGrid>(
        "map", latched, [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {grid_ = m;}));
    subs_.push_back(create_subscription<sensor_msgs::msg::PointCloud2>(
        "hazards/cloud", latched, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
          hazards_.clear();
          if (m->width * m->height == 0) {return;}
          sensor_msgs::PointCloud2ConstIterator<float> ix(*m, "x"), iy(*m, "y"), it(*m, "type");
          for (; ix != ix.end(); ++ix, ++iy, ++it) {
            if (!std::isnan(*ix) && !std::isnan(*iy)) {
              hazards_.push_back({*ix, *iy, static_cast<int>(*it)});
            }
          }
        }));
    subs_.push_back(create_subscription<visualization_msgs::msg::Marker>(
        "mirrors/markers", latched, [this](visualization_msgs::msg::Marker::ConstSharedPtr m) {
          mirrors_found_ = m->points;
        }));
    subs_.push_back(create_subscription<scout_interfaces::msg::MissionStatus>(
        "mission/status", latched,
        [this](scout_interfaces::msg::MissionStatus::ConstSharedPtr m) {mission_ = m;}));
    timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {sample();});
    t0_ = mono();
  }

  bool done() const
  {
    if (mono() - t0_ > max_s_) {return true;}
    return mission_ && (mission_->state == "DONE" || mission_->state == "FAILED");
  }

  void write()
  {
    YAML::Node r;
    r["world"] = world_->name;
    r["mission_state"] = mission_ ? mission_->state : std::string("none");
    r["mission_seconds"] = mission_ ? num(mission_->elapsed_s, 1) : YAML::Node();
    r["distance_m"] = stats_["distance_m"] ? stats_["distance_m"] : YAML::Node();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    double mean = nan, max = nan;
    if (!errors_.empty()) {
      mean = 0.0;
      max = 0.0;
      for (double e : errors_) {
        mean += e / errors_.size();
        max = std::max(max, e);
      }
    }
    YAML::Node loc;
    loc["mean"] = num(mean, 3);
    loc["p95"] = num(percentile(errors_, 95), 3);
    loc["max"] = num(max, 3);
    loc["final"] = num(errors_.empty() ? nan : errors_.back(), 3);
    r["localization_error_m"] = loc;
    if (!yaw_errors_.empty()) {
      double ym = 0.0, ymax = 0.0;
      for (double e : yaw_errors_) {
        ym += e / yaw_errors_.size();
        ymax = std::max(ymax, e);
      }
      YAML::Node h;
      h["mean"] = num(ym, 2);
      h["max"] = num(ymax, 2);
      h["final"] = num(yaw_errors_.back(), 2);
      r["heading_error_deg"] = h;
    } else {
      r["heading_error_deg"] = YAML::Node();
    }
    r["final_pose_vs_start"] = finalVsStart();
    r["coverage"] = coverage();
    r["hazards"] = hazardScore();
    r["mirrors"] = mirrorScore();
    YAML::Node safety;
    for (const char * k : {"collisions", "contact_s", "fell"}) {
      safety[k] = stats_[k] ? stats_[k] : YAML::Node();
    }
    r["safety"] = safety;
    YAML::Emitter e;
    e << r;
    std::ofstream(out_) << e.c_str() << "\n";
    std::cout << e.c_str() << std::endl;
  }

private:
  std::array<double, 2> mapToWorld(double x, double y) const
  {
    const auto & a = align_ ? *align_ : start_;
    const double c = std::cos(a[2]), s = std::sin(a[2]);
    return {a[0] + c * x - s * y, a[1] + s * x + c * y};
  }

  // Compare at one instant: truth from 0.25 s ago, and SLAM's pose (TF) at
  // exactly that stamp, so a robot turning in place isn't scored on the gap
  // between two messages' arrival times.
  void sample()
  {
    if (truth_hist_.size() < 10) {return;}
    const int64_t target = truth_hist_.back().stamp_ns - 250000000;
    const auto best = std::min_element(truth_hist_.begin(), truth_hist_.end(),
        [target](const TruthSample & a, const TruthSample & b) {
          return std::llabs(a.stamp_ns - target) < std::llabs(b.stamp_ns - target);
        });
    const TruthSample s = *best;
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_buffer_->lookupTransform("map", "base_footprint",
          tf2::TimePoint(std::chrono::nanoseconds(s.stamp_ns)));
    } catch (const tf2::TransformException &) {
      return;
    }
    const auto & q = t.transform.rotation;
    const double mx = t.transform.translation.x, my = t.transform.translation.y;
    const double myaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    if (!align_) {
      // SLAM's map starts wherever odometry was when its first scan came
      // in; line the two frames up there and measure drift from then on
      const double th = s.yaw - myaw;
      const double c = std::cos(th), sn = std::sin(th);
      align_ = std::array<double, 3>{s.x - (c * mx - sn * my), s.y - (sn * mx + c * my), th};
      start_truth_ = std::array<double, 3>{s.x, s.y, s.yaw};
    }
    const auto e = mapToWorld(mx, my);
    errors_.push_back(std::hypot(e[0] - s.x, e[1] - s.y));
    yaw_errors_.push_back(std::abs(wrap(myaw + (*align_)[2] - s.yaw)) * 180.0 / M_PI);
    if (trace_.is_open()) {
      if (trace_t0_ns_ == 0) {trace_t0_ns_ = s.stamp_ns;}
      trace_ << (s.stamp_ns - trace_t0_ns_) / 1e9 << ","
             << errors_.back() << "," << yaw_errors_.back() << "," << s.x << "," << s.y << ","
             << s.yaw * 180.0 / M_PI << "\n";
      trace_.flush();
    }
  }

  YAML::Node coverage() const
  {
    YAML::Node out(YAML::NodeType::Map);
    if (!grid_) {return out;}
    const auto & g = *grid_;
    const World & w = *world_;
    const double res = g.info.resolution;
    // true floor: inside the outer walls' bounding box, not inside furniture,
    // low obstacles or holes; sampled on a 10 cm grid
    double xmin = 1e9, xmax = -1e9, ymin = 1e9, ymax = -1e9;
    for (const auto & s : w.wall_segs) {
      xmin = std::min({xmin, s.x1, s.x2});
      xmax = std::max({xmax, s.x1, s.x2});
      ymin = std::min({ymin, s.y1, s.y2});
      ymax = std::max({ymax, s.y1, s.y2});
    }
    std::vector<const Polygon *> blocked;
    for (const auto * polys : {&w.box_polys, &w.low_polys, &w.cliffs}) {
      for (const auto & p : *polys) {blocked.push_back(&p);}
    }
    const auto & a = align_ ? *align_ : start_;
    const double c = std::cos(-a[2]), s = std::sin(-a[2]);
    int total = 0, known = 0;
    for (int ix = 0; xmin + 0.05 + ix * 0.1 < xmax; ++ix) {
      const double x = xmin + 0.05 + ix * 0.1;
      for (int iy = 0; ymin + 0.05 + iy * 0.1 < ymax; ++iy) {
        const double y = ymin + 0.05 + iy * 0.1;
        if (std::any_of(blocked.begin(), blocked.end(), [&](const Polygon * p) {
            return pointInPolygon(x, y, *p);
          }))
        {
          continue;
        }
        if (minDist(x, y, w.wall_segs) < 0.1) {continue;}
        ++total;
        const double mx = c * (x - a[0]) - s * (y - a[1]);  // world -> map
        const double my = s * (x - a[0]) + c * (y - a[1]);
        const int i = static_cast<int>(std::floor((mx - g.info.origin.position.x) / res));
        const int j = static_cast<int>(std::floor((my - g.info.origin.position.y) / res));
        if (i >= 0 && i < static_cast<int>(g.info.width) && j >= 0 &&
          j < static_cast<int>(g.info.height))
        {
          const int v = g.data[static_cast<size_t>(j) * g.info.width + i];
          if (v >= 0 && v <= 25) {++known;}
        }
      }
    }
    out["true_floor_m2"] = num(total * 0.01, 1);
    out["known_free_m2"] = num(known * 0.01, 1);
    out["percent"] = num(100.0 * known / std::max(1, total), 1);
    return out;
  }

  YAML::Node hazardScore() const
  {
    const World & w = *world_;
    std::vector<Hazard> pts;
    for (const auto & h : hazards_) {
      const auto p = mapToWorld(h.x, h.y);
      pts.push_back({p[0], p[1], h.type});
    }
    struct Feature
    {
      std::string name;
      std::vector<Segment> segs;
      std::vector<int> types;
    };
    std::vector<Feature> features;
    for (size_t i = 0; i < w.cliffs.size(); ++i) {
      features.push_back({"drop-off " + std::to_string(i + 1), segList({w.cliffs[i]}), {0, 2}});
    }
    for (size_t i = 0; i < w.tape.size(); ++i) {
      const auto & t = w.tape[i];
      const bool is_dock = w.dock && t.points.back() == w.dock->end;
      features.push_back({is_dock ? "dock strip" : "tape " + std::to_string(i + 1),
          segList({t.points}, false), {1, 2}});
    }
    if (!w.glass_segs.empty()) {features.push_back({"glass", w.glass_segs, {3}});}
    for (size_t i = 0; i < w.low_polys.size(); ++i) {
      features.push_back({"low obstacle " + std::to_string(i + 1), segList({w.low_polys[i]}),
          {3}});
    }
    YAML::Node found(YAML::NodeType::Map);
    std::vector<Segment> all_segs = w.wall_segs;
    for (const auto & f : features) {
      int hits = 0;
      for (const auto & p : pts) {
        if (std::find(f.types.begin(), f.types.end(), p.type) != f.types.end() &&
          minDist(p.x, p.y, f.segs) < found_radius_)
        {
          ++hits;
        }
      }
      found[f.name] = hits;
      all_segs.insert(all_segs.end(), f.segs.begin(), f.segs.end());
    }
    int false_alarms = 0;
    for (const auto & p : pts) {
      if (minDist(p.x, p.y, all_segs) > false_radius_) {++false_alarms;}
    }
    static const char * names[] = {"cliff", "tape", "boundary", "sonar"};
    std::vector<std::string> order;
    std::map<std::string, int> counts;
    for (const auto & p : pts) {
      const std::string k = (p.type >= 0 && p.type < 4) ? names[p.type] : std::to_string(p.type);
      if (!counts.count(k)) {order.push_back(k);}
      ++counts[k];
    }
    YAML::Node by_type(YAML::NodeType::Map);
    for (const auto & k : order) {by_type[k] = counts[k];}
    YAML::Node out;
    out["cells_by_type"] = by_type;
    out["cells_near_each_real_hazard"] = found;
    out["false_alarm_cells"] = false_alarms;
    return out;
  }

  // Each real mirror against the closest one found, plus free space mapped
  // outside the building: the fake rooms behind wall mirrors.
  YAML::Node mirrorScore() const
  {
    const World & w = *world_;
    YAML::Node out;
    const auto & a = align_ ? *align_ : start_;
    const double c = std::cos(a[2]), s = std::sin(a[2]);
    std::vector<Segment> found;  // in the world's frame
    for (size_t i = 0; i + 1 < mirrors_found_.size(); i += 2) {
      const auto & p = mirrors_found_[i];
      const auto & q = mirrors_found_[i + 1];
      found.push_back({a[0] + c * p.x - s * p.y, a[1] + s * p.x + c * p.y,
          a[0] + c * q.x - s * q.y, a[1] + s * q.x + c * q.y});
    }
    std::vector<bool> matched(found.size(), false);
    YAML::Node per(YAML::NodeType::Sequence);
    for (const auto & m : w.mirror_segs) {
      const double mx = 0.5 * (m.x1 + m.x2), my = 0.5 * (m.y1 + m.y2);
      const double len = std::hypot(m.x2 - m.x1, m.y2 - m.y1);
      const double ux = (m.x2 - m.x1) / len, uy = (m.y2 - m.y1) / len;
      YAML::Node row;
      int best = -1;
      double best_d = false_mirror_radius_;
      for (size_t i = 0; i < found.size(); ++i) {
        const double d = minDist(0.5 * (found[i].x1 + found[i].x2),
            0.5 * (found[i].y1 + found[i].y2), {m});
        if (d < best_d) {
          best_d = d;
          best = static_cast<int>(i);
        }
      }
      row["found"] = best >= 0;
      if (best >= 0) {
        matched[best] = true;
        const Segment & f = found[best];
        const double fl = std::hypot(f.x2 - f.x1, f.y2 - f.y1);
        const double fa = (f.x1 - mx) * uy - (f.y1 - my) * ux;
        const double fb = (f.x2 - mx) * uy - (f.y2 - my) * ux;
        row["plane_error_m"] = num(0.5 * (std::abs(fa) + std::abs(fb)), 3);
        row["angle_error_deg"] = num(180.0 / M_PI * std::abs(std::asin(std::clamp(
          (fa - fb) / std::max(fl, 1e-3), -1.0, 1.0))), 2);
        row["true_width_m"] = num(len, 2);
        row["found_width_m"] = num(fl, 2);
      }
      per.push_back(row);
    }
    out["real"] = per;
    out["false_mirrors"] = static_cast<int>(std::count(matched.begin(), matched.end(), false));

    double phantom = 0.0;
    if (grid_) {
      double xmin = 1e9, xmax = -1e9, ymin = 1e9, ymax = -1e9;
      for (const auto & sg : w.wall_segs) {
        xmin = std::min({xmin, sg.x1, sg.x2});
        xmax = std::max({xmax, sg.x1, sg.x2});
        ymin = std::min({ymin, sg.y1, sg.y2});
        ymax = std::max({ymax, sg.y1, sg.y2});
      }
      const auto & g = *grid_;
      const double res = g.info.resolution;
      for (unsigned j = 0; j < g.info.height; ++j) {
        for (unsigned i = 0; i < g.info.width; ++i) {
          const int v = g.data[static_cast<size_t>(j) * g.info.width + i];
          if (v < 0 || v > 25) {continue;}
          const double px = g.info.origin.position.x + (i + 0.5) * res;
          const double py = g.info.origin.position.y + (j + 0.5) * res;
          const double x = a[0] + c * px - s * py, y = a[1] + s * px + c * py;
          if (x < xmin - 0.15 || x > xmax + 0.15 || y < ymin - 0.15 || y > ymax + 0.15) {
            phantom += res * res;
          }
        }
      }
    }
    out["free_m2_outside_building"] = num(phantom, 2);
    return out;
  }

  // Where the robot really ended up, in its start frame (docking accuracy).
  YAML::Node finalVsStart() const
  {
    if (!truth_ || !start_truth_) {return YAML::Node();}
    const auto & s = *start_truth_;
    const double dx = (*truth_)[0] - s[0], dy = (*truth_)[1] - s[1];
    const double c = std::cos(-s[2]), sn = std::sin(-s[2]);
    YAML::Node out;
    out["along_m"] = num(c * dx - sn * dy, 3);
    out["sideways_m"] = num(sn * dx + c * dy, 3);
    out["heading_deg"] = num(wrap((*truth_)[2] - s[2]) * 180.0 / M_PI, 2);
    return out;
  }

  std::unique_ptr<World> world_;
  std::string out_;
  double max_s_, found_radius_, false_radius_, false_mirror_radius_{0.5};
  std::vector<geometry_msgs::msg::Point> mirrors_found_;
  std::array<double, 3> start_;
  std::optional<std::array<double, 3>> align_;  // world <- map, fixed at the first sample
  std::optional<std::array<double, 3>> truth_, start_truth_;
  std::deque<TruthSample> truth_hist_;
  YAML::Node stats_{YAML::NodeType::Map};
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;
  std::vector<Hazard> hazards_;
  scout_interfaces::msg::MissionStatus::ConstSharedPtr mission_;
  std::vector<double> errors_, yaw_errors_;
  std::ofstream trace_;
  int64_t trace_t0_ns_ = 0;
  double t0_ = 0.0;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace scout_sim

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<scout_sim::Evaluate>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  while (rclcpp::ok() && !node->done()) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  // last map / hazard updates (skipped after Ctrl-C: the context is gone)
  for (int i = 0; i < 100 && rclcpp::ok(); ++i) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  node->write();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
