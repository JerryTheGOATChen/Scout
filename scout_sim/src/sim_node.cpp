// Simulator of the robot's physical layer, at the serial-port boundary.
//
// It replaces only what can't run on a PC: the motors, the world and the
// sensors. Everything above the USB cable is the real code:
//
//   base_bridge (real) <--pty, real protocol--> firmware logic (real, linked in)
//                                                      |
//                                        motors / line sensors / sonar (simulated)
//
// plus /scan in the RPLIDAR C1 driver's format (720 beams with intensities,
// index 0 measured last, as recorded from a real C1), and /imu/data in imu_node's format only with imu:=true (the stock
// ELEGOO V2/V3 car has no IMU). The motors are deliberately not the model
// base_bridge assumes (different deadbands and gains per side, skid on turns),
// so the heading loop and the lidar odometry have something to correct.
//
// Time: the simulator publishes /clock (run everything else with use_sim_time).
// Its clock advances with the physics loop, so a wall clock that jumps (WSL2
// does, by up to a second) can't scramble the timestamps.
//
// Ground truth: /sim/ground_truth (frame sim_world; static TF map -> sim_world
// lines it up with the SLAM map), the world as markers on /sim/world,
// collisions and falls on /sim/events and /sim/stats.
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "core/fw_core.h"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "scout_sim/world.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace scout_sim
{

namespace
{

constexpr double kInf = std::numeric_limits<double>::infinity();

double mono()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

// "0.12" for the stats JSON: rounded, no trailing zeros
std::string fmt(double v, int digits)
{
  char b[48];
  std::snprintf(b, sizeof(b), "%.*f", digits, v);
  std::string s = b;
  while (s.find('.') != std::string::npos && s.back() == '0') {s.pop_back();}
  if (s.back() == '.') {s += '0';}
  return s == "-0.0" ? "0.0" : s;
}

struct TruePose
{
  double t, x, y, th;  // th unwrapped, so it interpolates across +-pi
};

}  // namespace

class SimNode : public rclcpp::Node
{
public:
  SimNode()
  : Node("scout_sim"), steady_(RCL_STEADY_TIME)
  {
    const std::string world_file = declare_parameter("world_file", "");
    const std::string geometry_file = declare_parameter("geometry_file", "");
    profile_ = static_cast<int>(declare_parameter("profile", 3));
    corner_ir_ = declare_parameter("corner_sensors", false);
    const bool dock = declare_parameter("dock", true);
    pty_link_ = declare_parameter("pty_link", "/tmp/scout_sim_serial");
    rate_ = declare_parameter("rate_hz", 250.0);
    lidar_rate_ = declare_parameter("lidar_rate_hz", 10.0);
    beams_ = static_cast<int>(declare_parameter("lidar_beams", 720));
    lidar_noise_ = declare_parameter("lidar_noise", 0.01);
    lidar_max_ = declare_parameter("lidar_max_range", 12.0);
    imu_ = declare_parameter("imu", false);
    imu_rate_ = declare_parameter("imu_rate_hz", 100.0);
    // residual bias after imu_node's startup calibration (the raw chip's is ~10x)
    const double gyro_bias = declare_parameter("gyro_bias", 0.0008);
    sonar_fov_ = declare_parameter("sonar_fov", 0.26);
    mirror_direct_cos_ = declare_parameter("mirror_direct_cos", 0.9986);  // within ~3 deg
    mirror_direct_prob_ = declare_parameter("mirror_direct_prob", 0.5);
    const int seed = static_cast<int>(declare_parameter("seed", 1));
    // the "true" motors: deliberately not what base_bridge assumes
    m_.left_deadband = declare_parameter("true_left_deadband", 55.0);
    m_.left_gain = declare_parameter("true_left_gain", 0.00205);
    m_.right_deadband = declare_parameter("true_right_deadband", 63.0);
    m_.right_gain = declare_parameter("true_right_gain", 0.00190);
    m_.skid = declare_parameter("true_skid_factor", 1.55);
    m_.spin_friction = declare_parameter("true_spin_friction_pwm", 22.0);
    m_.tau = declare_parameter("true_motor_tau", 0.08);
    m_.tau_brake = declare_parameter("true_brake_tau", 0.03);
    m_.noise = declare_parameter("true_speed_noise", 0.03);
    if (world_file.empty() || geometry_file.empty()) {
      throw std::runtime_error("world_file and geometry_file parameters are required");
    }
    rng_.seed(static_cast<unsigned>(seed));

    const YAML::Node g = YAML::LoadFile(geometry_file);
    track_ = g["wheel"]["track"].as<double>();
    const double wheelbase = g["wheel"]["wheelbase"].as<double>();
    const YAML::Node fp = g["footprint"];
    const double hl = fp["length"].as<double>() / 2, hw = fp["width"].as<double>() / 2;
    const double xo = fp["x_offset"] ? fp["x_offset"].as<double>() : 0.0;
    footprint_ = {Point{xo + hl, hw}, Point{xo - hl, hw}, Point{xo - hl, -hw},
      Point{xo + hl, -hw}};
    for (const int sx : {1, -1}) {
      for (const int sy : {1, -1}) {wheels_.push_back({sx * wheelbase / 2, sy * track_ / 2});}
    }
    const YAML::Node ls = g["line_sensors"], cs = g["corner_sensors"];
    const double lx = ls["x"].as<double>(), sp = ls["spacing"].as<double>();
    ir_pos_ = {Point{lx, sp}, Point{lx, 0.0}, Point{lx, -sp},
      Point{cs["x"].as<double>(), cs["y"].as<double>()},
      Point{cs["x"].as<double>(), -cs["y"].as<double>()}};
    sonar_x_ = g["sonar"]["x"].as<double>();
    sonar_y_ = g["sonar"]["y"].as<double>();
    sonar_face_ = g["sonar"]["face_offset"].as<double>();
    lidar_x_ = g["lidar"]["x"].as<double>();
    lidar_y_ = g["lidar"]["y"].as<double>();
    lidar_yaw_ = g["lidar"]["yaw"].as<double>();

    world_ = std::make_unique<World>(world_file);
    x_ = world_->start[0];
    y_ = world_->start[1];
    th_ = world_->start[2] * M_PI / 180.0;
    start_ = {x_, y_, th_};
    th_unwrapped_ = last_th_ = th_;
    if (dock) {world_->addDockTape(x_ + std::cos(th_) * lx, y_ + std::sin(th_) * lx, th_);}
    bias_ = gyro_bias;
    history_len_ = static_cast<size_t>(rate_ * 0.5);

    has_vbat_ = profile_ == 4;
    scout_fw::Features f;
    f.analog_ir = profile_ == 4;
    f.has_vbat = has_vbat_;
    f.has_button = false;
    f.corner_ir = corner_ir_;
    fw_.begin(static_cast<uint8_t>(profile_), f, 0);

    openPty();

    sim_epoch_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();  // sim time starts today
    clock_pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", 10);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
    gt_pub_ = create_publisher<nav_msgs::msg::Odometry>("sim/ground_truth", 10);
    const auto latched = rclcpp::QoS(1).transient_local();
    world_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("sim/world", latched);
    event_pub_ = create_publisher<std_msgs::msg::String>("sim/events", 10);
    stats_pub_ = create_publisher<std_msgs::msg::String>("sim/stats", latched);
    publishStaticTf();
    publishWorld();
    RCLCPP_INFO(get_logger(), "world \"%s\", kit profile %d%s; serial on %s",
      world_->name.c_str(), profile_, corner_ir_ ? " + corner sensors" : "", pty_link_.c_str());

    thread_ = std::thread([this]() {run();});
  }

  ~SimNode() override
  {
    stop_ = true;
    if (thread_.joinable()) {thread_.join();}
    std::error_code ec;
    std::filesystem::remove(pty_link_, ec);
    if (master_ >= 0) {::close(master_);}
    if (slave_ >= 0) {::close(slave_);}
  }

  bool failed() const {return failed_;}

private:
  struct TrueMotors
  {
    double left_deadband, left_gain, right_deadband, right_gain;
    double skid, spin_friction, tau, tau_brake, noise;
  };

  // A pseudo-terminal: base_bridge opens the slave side through pty_link like
  // a USB serial port. We keep the slave open too, so the link survives
  // base_bridge closing and reopening it.
  void openPty()
  {
    master_ = ::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);
    if (master_ < 0 || ::grantpt(master_) != 0 || ::unlockpt(master_) != 0) {
      throw std::runtime_error(std::string("cannot create a pty: ") + std::strerror(errno));
    }
    const std::string slave_name = ::ptsname(master_);
    slave_ = ::open(slave_name.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
    if (slave_ < 0) {throw std::runtime_error("cannot open " + slave_name);}
    termios tio{};
    ::tcgetattr(slave_, &tio);
    ::cfmakeraw(&tio);
    ::tcsetattr(slave_, TCSANOW, &tio);
    ::fcntl(master_, F_SETFL, ::fcntl(master_, F_GETFL) | O_NONBLOCK);
    std::error_code ec;
    std::filesystem::remove(pty_link_, ec);
    std::filesystem::create_symlink(slave_name, pty_link_);
  }

  // ---------------------------------------------------------------- geometry

  Point toWorld(double lx, double ly) const {return toWorld(lx, ly, x_, y_, th_);}

  static Point toWorld(double lx, double ly, double x, double y, double th)
  {
    const double c = std::cos(th), s = std::sin(th);
    return {x + c * lx - s * ly, y + s * lx + c * ly};
  }

  std::array<Point, 4> footprintAt(double x, double y, double th) const
  {
    std::array<Point, 4> out;
    for (size_t i = 0; i < 4; ++i) {out[i] = toWorld(footprint_[i].x, footprint_[i].y, x, y, th);}
    return out;
  }

  builtin_interfaces::msg::Time stamp(double sim_t) const
  {
    const int64_t ns = sim_epoch_ns_ + static_cast<int64_t>(std::llround(sim_t * 1e9));
    builtin_interfaces::msg::Time t;
    t.sec = static_cast<int32_t>(ns / 1000000000);
    t.nanosec = static_cast<uint32_t>(ns % 1000000000);
    return t;
  }

  double gauss(double sd) {return std::normal_distribution<double>(0.0, sd)(rng_);}

  // ---------------------------------------------------------------- main loop

  void run()
  {
    try {
      loop();
    } catch (const std::exception & e) {
      if (!stop_ && rclcpp::ok()) {  // a real bug; after shutdown, publishing just fails
        RCLCPP_FATAL(get_logger(), "simulator loop died: %s", e.what());
        failed_ = true;
        rclcpp::shutdown();
      }
    }
  }

  void loop()
  {
    const double dt = 1.0 / rate_;
    const double t0 = mono();
    double next_tick = t0, next_scan = t0 + 0.5, next_imu = t0, next_gt = t0, next_stats = t0;
    double prev_v = 0.0;
    int64_t steps = 0;
    char buf[4096];
    while (!stop_ && rclcpp::ok()) {
      const double now = mono();
      if (now < next_tick) {
        std::this_thread::sleep_for(std::chrono::duration<double>(std::min(next_tick - now,
          0.002)));
        continue;
      }
      next_tick += dt;
      if (now - next_tick > 0.1) {next_tick = now + dt;}  // fell far behind: resync
      const auto sim_ms = static_cast<uint32_t>(sim_t_ * 1000.0);

      // serial in
      const ssize_t n = ::read(master_, buf, sizeof(buf));
      for (ssize_t i = 0; i < n; ++i) {fw_.feed(buf[i]);}

      // firmware step
      scout_fw::Inputs in;
      in.now_ms = sim_ms;
      const auto ir = irRaw();
      std::copy(ir.begin(), ir.end(), in.ir_raw);
      in.sonar_echo_us = -1;
      if (pending_echo_ && sim_ms >= pending_echo_->first) {
        in.sonar_echo_us = pending_echo_->second;
        pending_echo_.reset();
      }
      in.vbat_mv = has_vbat_ ? 7600 : 0;
      in.button_pressed = false;
      scout_fw::Outputs out;
      fw_.step(in, out);
      if (out.trigger_ping) {ping(sim_ms);}
      servo(out.servo_deg, dt);

      // serial out; nobody reading is fine, like a USB cable with no host
      uint16_t k;
      while ((k = fw_.readTx(buf, sizeof(buf))) > 0) {
        if (::write(master_, buf, k) < 0) {break;}
      }

      physics(out.pwm_left, out.pwm_right, dt);
      ++steps;
      sim_t_ = steps * dt;
      th_unwrapped_ += wrap(th_ - last_th_);
      last_th_ = th_;
      history_.push_back({sim_t_, x_, y_, th_unwrapped_});
      if (history_.size() > history_len_) {history_.pop_front();}
      if (steps % 2 == 0) {
        rosgraph_msgs::msg::Clock c;
        c.clock = stamp(sim_t_);
        clock_pub_->publish(c);
      }

      if (now >= next_scan) {
        next_scan += 1.0 / lidar_rate_;
        publishScan(sim_t_);
      }
      if (now >= next_imu) {
        next_imu += 1.0 / imu_rate_;
        const double acc = (v_ - prev_v) * imu_rate_;
        prev_v = v_;
        if (imu_) {publishImu(acc);}
      }
      if (now >= next_gt) {
        next_gt += 0.05;
        publishGroundTruth();
      }
      if (now >= next_stats) {
        next_stats += 1.0;
        std_msgs::msg::String s;
        s.data = "{\"collisions\": " + std::to_string(collisions_) +
          ", \"contact_s\": " + fmt(contact_time_, 2) +
          ", \"fell\": " + (fell_ ? "true" : "false") +
          ", \"distance_m\": " + fmt(distance_, 2) +
          ", \"x\": " + fmt(x_, 3) + ", \"y\": " + fmt(y_, 3) + ", \"yaw\": " + fmt(th_, 3) + "}";
        stats_pub_->publish(s);
      }
    }
  }

  // ---------------------------------------------------------------- physics

  static double sideTarget(double pwm, double deadband, double gain)
  {
    const double mag = std::abs(pwm) - deadband;
    return mag > 0 ? std::copysign(gain * mag, pwm) : 0.0;
  }

  void physics(int pwm_l, int pwm_r, double dt)
  {
    if (fell_) {return;}
    const bool spinning = pwm_l * pwm_r < 0 &&
      std::abs(pwm_l + pwm_r) < 0.3 * (std::abs(pwm_l) + std::abs(pwm_r));
    const double extra = spinning ? m_.spin_friction : 0.0;
    const double tl = sideTarget(pwm_l, m_.left_deadband + extra, m_.left_gain);
    const double tr = sideTarget(pwm_r, m_.right_deadband + extra, m_.right_gain);
    auto lag = [&](double cur, double target, int pwm) {
        const double tau = (pwm == 0 || std::abs(target) < std::abs(cur)) ? m_.tau_brake : m_.tau;
        return cur + (target - cur) * (1.0 - std::exp(-dt / tau));
      };
    vl_ = lag(vl_, tl, pwm_l);
    vr_ = lag(vr_, tr, pwm_r);
    const double noise = 1.0 + gauss(m_.noise);
    const double v = 0.5 * (vl_ + vr_) * noise;
    const double w = (vr_ - vl_) / (track_ * m_.skid) * noise;
    const double nth = th_ + w * dt;
    const double nx = x_ + v * std::cos(th_ + 0.5 * w * dt) * dt;
    const double ny = y_ + v * std::sin(th_ + 0.5 * w * dt) * dt;

    if (world_->collides(footprintAt(nx, ny, nth)) &&
      !world_->collides(footprintAt(x_, y_, th_)))
    {
      // bumped into something: wheels stall
      if (!in_contact_) {
        ++collisions_;
        char b[64];
        std::snprintf(b, sizeof(b), "collision at %.2f,%.2f", x_, y_);
        event(b);
        RCLCPP_WARN_THROTTLE(get_logger(), steady_, 5000, "collision #%d at (%.2f, %.2f)",
          collisions_, x_, y_);
      }
      in_contact_ = true;
      contact_time_ += dt;
      vl_ = vr_ = v_ = w_ = 0.0;
      return;
    }
    in_contact_ = false;
    distance_ += std::abs(v) * dt;
    x_ = nx;
    y_ = ny;
    th_ = wrap(nth);
    v_ = v;
    w_ = w;
    for (const auto & wh : wheels_) {
      const Point p = toWorld(wh.x, wh.y);
      if (world_->overCliff(p.x, p.y)) {
        fell_ = true;
        v_ = w_ = 0.0;
        char b[64];
        std::snprintf(b, sizeof(b), "fell at %.2f,%.2f", x_, y_);
        event(b);
        RCLCPP_ERROR(get_logger(), "ROBOT FELL down a drop-off at (%.2f, %.2f)", x_, y_);
        return;
      }
    }
  }

  void event(const std::string & text)
  {
    std_msgs::msg::String m;
    m.data = text;
    event_pub_->publish(m);
  }

  // ---------------------------------------------------------------- sensors

  std::array<uint16_t, 5> irRaw()
  {
    std::array<uint16_t, 5> raw{};
    for (size_t i = 0; i < 5; ++i) {
      const Point p = toWorld(ir_pos_[i].x, ir_pos_[i].y);
      const Surface surface = world_->floorAt(p.x, p.y);
      if (i >= 3) {
        raw[i] = surface == Surface::Floor ? 0 : 1;  // corner TCRT5000: HIGH when nothing reflects
      } else if (profile_ == 4) {
        double mean = 90, sd = 15;
        if (surface == Surface::Line) {mean = 620, sd = 40;}
        if (surface == Surface::Void) {mean = 1000, sd = 8;}
        raw[i] = static_cast<uint16_t>(std::clamp(mean + gauss(sd), 0.0, 1023.0));
      } else {
        // the V2/V3 module with the firmware's default ir_dark_level 0
        raw[i] = surface == Surface::Floor ? 1 : 0;
      }
    }
    return raw;
  }

  void servo(int servo_deg, double dt)
  {
    const double target = (servo_deg - 90) * M_PI / 180.0;  // firmware defaults: center 90, sign +1
    const double step = 600.0 * M_PI / 180.0 * dt;           // SG90 ~0.1 s / 60 deg
    servo_angle_ += std::clamp(target - servo_angle_, -step, step);
  }

  void ping(uint32_t sim_ms)
  {
    const Point m = toWorld(sonar_x_, sonar_y_);
    const double heading = th_ + servo_angle_;
    const double ox = m.x + sonar_face_ * std::cos(heading);
    const double oy = m.y + sonar_face_ * std::sin(heading);
    const auto r = world_->sonar(ox, oy, heading, sonar_fov_);
    if (!r || *r > 4.0) {
      pending_echo_ = std::make_pair(sim_ms + 30, 0);
      return;
    }
    const double range = std::max(0.02, *r + gauss(0.004));
    const auto echo_us = static_cast<int32_t>(range * 1000.0 / 0.1715);
    const auto delay = static_cast<uint32_t>(std::max(1, static_cast<int>(2 * range / 343.0 *
      1000) + 1));
    pending_echo_ = std::make_pair(sim_ms + delay, echo_us);
  }

  TruePose poseAt(double t) const
  {
    if (history_.size() < 2) {return {t, x_, y_, th_unwrapped_};}
    if (t <= history_.front().t) {return history_.front();}
    if (t >= history_.back().t) {return history_.back();}
    const auto it = std::lower_bound(history_.begin(), history_.end(), t,
        [](const TruePose & p, double v) {return p.t < v;});
    const TruePose & b = *it;
    const TruePose & a = *(it - 1);
    const double f = (t - a.t) / (b.t - a.t);
    return {t, a.x + f * (b.x - a.x), a.y + f * (b.y - a.y), a.th + f * (b.th - a.th)};
  }

  // One sweep in rplidar_ros's format, as measured on a real C1 (Standard
  // mode, angle_compensate): 720 beams from -179 to +180 deg, newest beam at
  // index 0, stamped at the start of the sweep, intensities 0 for no return
  // and otherwise ~40 at 0.3 m falling to ~12 at 2.4 m.
  void publishScan(double now)
  {
    const int n = beams_;
    const double scan_time = 1.0 / lidar_rate_;
    const double t_start = now - scan_time;
    const double angle_min = M_PI - 359.0 * M_PI / 180.0;
    const double inc = (359.0 * M_PI / 180.0) / (n - 1);
    sensor_msgs::msg::LaserScan msg;
    msg.ranges.resize(n);
    msg.intensities.resize(n);
    std::uniform_real_distribution<double> uni(0.0, 1.0);
    for (int i = 0; i < n; ++i) {
      // the C1 spins clockwise: beam i is measured at t_start + (n-1-i)*dt
      const TruePose p = poseAt(t_start + (n - 1 - i) * scan_time / (n - 1));
      const Point o = toWorld(lidar_x_, lidar_y_, p.x, p.y, p.th);
      const double a = p.th + lidar_yaw_ + angle_min + i * inc;
      const LidarHit hit = world_->lidarRay(o.x, o.y, a, lidar_max_);
      double r = hit.range;
      double grazing = 0.0;  // 0 head-on, 1 parallel to the surface
      if (hit.index >= 0) {
        const Segment & sg = world_->lidar_segs[hit.index];
        const double ex = sg.x2 - sg.x1, ey = sg.y2 - sg.y1;
        grazing = 1.0 - std::abs(std::cos(hit.last_angle) * ey - std::sin(hit.last_angle) * ex) /
          std::hypot(ex, ey);
      }
      // Nearly head-on, some light scatters straight back off the glass
      // (dust, the silvering): the true surface, now and then.
      if (hit.bounces > 0 && hit.first_cos > mirror_direct_cos_ &&
        uni(rng_) < mirror_direct_prob_)
      {
        r = hit.first_mirror;
        grazing = 0.0;
      }
      r = std::isfinite(r) ? r + gauss(1.0) * (lidar_noise_ + 0.004 * r) : kInf;
      // returns go missing now and then, more often off grazing surfaces
      // (the real one flickers at edges); the C1 measures from 5 cm, and
      // rplidar_ros publishes those short ranges with range_min 0.15
      const bool dropped = uni(rng_) < 0.01 + 0.25 * grazing * grazing * grazing;
      if (dropped || r < 0.05 || r > lidar_max_) {r = kInf;}
      msg.ranges[i] = static_cast<float>(r);
      // whole numbers 1..63, like the C1's quality >> 2
      msg.intensities[i] = std::isfinite(r) ? static_cast<float>(std::round(std::clamp(
          55.0 / (1.0 + 1.5 * r) * (1.0 - 0.6 * grazing) * (hit.bounces > 0 ? 0.7 : 1.0) +
          gauss(2.0), 1.0, 63.0))) : 0.0f;
    }
    msg.header.stamp = stamp(t_start);
    msg.header.frame_id = "laser";
    msg.angle_min = static_cast<float>(angle_min);
    msg.angle_max = static_cast<float>(M_PI);
    msg.angle_increment = static_cast<float>(inc);
    msg.time_increment = static_cast<float>(scan_time / (n - 1));
    msg.scan_time = static_cast<float>(scan_time);
    msg.range_min = 0.15f;
    msg.range_max = static_cast<float>(lidar_max_);
    scan_pub_->publish(msg);
  }

  void publishImu(double acc)
  {
    bias_ += gauss(2e-5);
    sensor_msgs::msg::Imu m;
    m.header.stamp = stamp(sim_t_);
    m.header.frame_id = "imu_link";
    m.orientation_covariance[0] = -1.0;
    m.angular_velocity.x = gauss(0.004);
    m.angular_velocity.y = gauss(0.004);
    m.angular_velocity.z = w_ + bias_ + gauss(0.004);
    m.linear_acceleration.x = acc + gauss(0.08);
    m.linear_acceleration.y = v_ * w_ + gauss(0.08);
    m.linear_acceleration.z = 9.81 + gauss(0.08);
    const double gv = 0.015 * 0.015, av = 0.15 * 0.15;
    m.angular_velocity_covariance = {gv, 0.0, 0.0, 0.0, gv, 0.0, 0.0, 0.0, gv};
    m.linear_acceleration_covariance = {av, 0.0, 0.0, 0.0, av, 0.0, 0.0, 0.0, av};
    imu_pub_->publish(m);
  }

  void publishGroundTruth()
  {
    nav_msgs::msg::Odometry o;
    o.header.stamp = stamp(sim_t_);
    o.header.frame_id = "sim_world";
    o.child_frame_id = "sim_base";
    o.pose.pose.position.x = x_;
    o.pose.pose.position.y = y_;
    o.pose.pose.orientation.z = std::sin(th_ / 2);
    o.pose.pose.orientation.w = std::cos(th_ / 2);
    o.twist.twist.linear.x = v_;
    o.twist.twist.angular.z = w_;
    gt_pub_->publish(o);
  }

  // ---------------------------------------------------------------- static outputs

  void publishStaticTf()
  {
    // SLAM's map frame starts where the robot starts, so sim_world sits at
    // the inverse of the start pose in map.
    const double x0 = start_[0], y0 = start_[1], th0 = start_[2];
    const double c = std::cos(-th0), s = std::sin(-th0);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp(0.0);
    tf.header.frame_id = "map";
    tf.child_frame_id = "sim_world";
    tf.transform.translation.x = -(c * x0 - s * y0);
    tf.transform.translation.y = -(s * x0 + c * y0);
    tf.transform.rotation.z = std::sin(-th0 / 2);
    tf.transform.rotation.w = std::cos(-th0 / 2);
    static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    static_tf_->sendTransform(tf);
  }

  void publishWorld()
  {
    visualization_msgs::msg::MarkerArray arr;
    auto add = [&](const std::string & ns, const std::vector<Segment> & segs,
        std::array<float, 4> rgba, double width, double z) {
        visualization_msgs::msg::Marker mk;
        mk.header.frame_id = "sim_world";
        mk.header.stamp = stamp(0.0);
        mk.ns = ns;
        mk.id = 0;
        mk.type = visualization_msgs::msg::Marker::LINE_LIST;
        mk.action = visualization_msgs::msg::Marker::ADD;
        mk.pose.orientation.w = 1.0;
        mk.scale.x = mk.scale.y = mk.scale.z = width;
        mk.color.r = rgba[0];
        mk.color.g = rgba[1];
        mk.color.b = rgba[2];
        mk.color.a = rgba[3];
        for (const auto & s : segs) {
          geometry_msgs::msg::Point a, b;
          a.x = s.x1;
          a.y = s.y1;
          a.z = z;
          b.x = s.x2;
          b.y = s.y2;
          b.z = z;
          mk.points.push_back(a);
          mk.points.push_back(b);
        }
        arr.markers.push_back(mk);
      };
    const World & w = *world_;
    add("walls", w.wall_segs, {0.2f, 0.2f, 0.2f, 1.0f}, 0.04, 0.2);
    add("glass", w.glass_segs, {0.3f, 0.8f, 1.0f, 1.0f}, 0.05, 0.2);
    add("mirrors", w.mirror_segs, {1.0f, 0.2f, 0.8f, 1.0f}, 0.05, 0.2);
    add("low_obstacles", w.low_segs, {0.6f, 0.4f, 0.2f, 1.0f}, 0.04, 0.05);
    std::vector<Segment> cliff_segs, tape_segs;
    for (const auto & poly : w.cliffs) {
      const auto s = polylineSegments(poly, true);
      cliff_segs.insert(cliff_segs.end(), s.begin(), s.end());
    }
    for (const auto & t : w.tape) {
      const auto s = polylineSegments(t.points);
      tape_segs.insert(tape_segs.end(), s.begin(), s.end());
    }
    add("cliffs", cliff_segs, {0.9f, 0.1f, 0.1f, 1.0f}, 0.05, 0.01);
    add("tape", tape_segs, {0.05f, 0.05f, 0.05f, 1.0f}, 0.048, 0.005);
    world_pub_->publish(arr);
  }

  // parameters
  int profile_;
  bool corner_ir_, has_vbat_ = false, imu_ = false;
  std::string pty_link_;
  double rate_, lidar_rate_, lidar_noise_, lidar_max_, imu_rate_, sonar_fov_;
  double mirror_direct_cos_, mirror_direct_prob_;
  int beams_;
  TrueMotors m_;

  // robot geometry
  double track_;
  std::array<Point, 4> footprint_;
  std::vector<Point> wheels_;
  std::array<Point, 5> ir_pos_;
  double sonar_x_, sonar_y_, sonar_face_, lidar_x_, lidar_y_, lidar_yaw_;

  // world and state (the loop thread only, after construction)
  std::unique_ptr<World> world_;
  std::array<double, 3> start_;
  double x_ = 0, y_ = 0, th_ = 0;
  double vl_ = 0, vr_ = 0, v_ = 0, w_ = 0;
  double bias_ = 0;
  double th_unwrapped_ = 0, last_th_ = 0;
  std::deque<TruePose> history_;
  size_t history_len_ = 125;
  double servo_angle_ = 0.0;  // actual sonar angle, rad (servo lags the command)
  std::optional<std::pair<uint32_t, int32_t>> pending_echo_;  // (due ms, echo us)
  int collisions_ = 0;
  bool in_contact_ = false;
  double contact_time_ = 0.0;
  bool fell_ = false;
  double distance_ = 0.0;
  double sim_t_ = 0.0;
  int64_t sim_epoch_ns_ = 0;
  std::mt19937 rng_;
  scout_fw::Core fw_;
  int master_ = -1, slave_ = -1;

  rclcpp::Clock steady_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr gt_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr world_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_, stats_pub_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;

  std::atomic<bool> stop_{false};
  std::atomic<bool> failed_{false};
  std::thread thread_;
};

}  // namespace scout_sim

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    auto node = std::make_shared<scout_sim::SimNode>();
    rclcpp::spin(node);
    code = node->failed() ? 1 : 0;
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("scout_sim"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
