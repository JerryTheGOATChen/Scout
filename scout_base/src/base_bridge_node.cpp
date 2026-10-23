// ROS 2 driver for the Uno: /cmd_vel in; line sensors, sonar and flags out.
//
// Velocity control happens here, on the Pi, because the sensor that measures
// motion (the lidar) is on the Pi: /cmd_vel goes through the motor model and a
// yaw-rate loop and becomes per-side PWM. The Uno ramps it, applies its
// reflexes and reports what it actually applied. The yaw-rate loop measures
// the turn rate with a gyro if the robot has one (imu/data), otherwise with
// the fused odometry (odometry/filtered: the lidar's scan matching), which is
// slower and later, so it runs with gentler gains.
//
// Publishes
//   base/state      scout_interfaces/BaseState  50 Hz
//   sonar/range     sensor_msgs/Range           every ping (~20 Hz), frame sonar_link
//   base/odom_cmd   nav_msgs/Odometry           twist the applied PWM should give
//                                               (a weak prior for the EKF: no encoders)
//   base/battery    sensor_msgs/BatteryState    1 Hz, V4 kits only
//   tf              sonar_mount -> sonar_link   the servo angle of each ping
// Subscribes
//   cmd_vel          geometry_msgs/Twist
//   imu/data         sensor_msgs/Imu            gyro for the yaw-rate loop (optional)
//   odometry/filtered nav_msgs/Odometry         turn rate for the loop when there's no gyro
//   base/ir_override std_msgs/Float32           suspend the IR reflex for N seconds
//   base/estop       std_msgs/Bool
//   base/sonar_sweep std_msgs/Int16MultiArray   [center, half_width, step] degrees;
//                                               empty array = back to automatic
//   base/raw_pwm     std_msgs/Int16MultiArray   [left, right]: bypass the motor model
//                                               (motor_calibration uses this)
//
// A reader thread owns the serial port (open, read, reconnect); everything
// else runs in the executor. mutex_ guards the shared state, port_mutex_ the
// writes; take them in that order.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "scout_base/motor_model.hpp"
#include "scout_base/param_utils.hpp"
#include "scout_base/protocol.hpp"
#include "scout_base/serial_port.hpp"
#include "scout_interfaces/msg/base_state.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace scout_base
{

namespace proto = protocol;

namespace
{

double mono()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Firmware settings, sent to the Uno on every connect and when changed live.
const std::vector<std::pair<std::string, rclcpp::ParameterValue>> & firmwareParams()
{
  static const std::vector<std::pair<std::string, rclcpp::ParameterValue>> p = {
    {"watchdog_ms", rclcpp::ParameterValue(300)},
    {"ramp_pwm_per_s", rclcpp::ParameterValue(1500)},
    {"motor_flags", rclcpp::ParameterValue(0)},
    {"ir_reflex", rclcpp::ParameterValue(true)},
    {"ir_dark_level", rclcpp::ParameterValue(0)},
    {"ir_line_threshold", rclcpp::ParameterValue(250)},
    {"ir_void_threshold", rclcpp::ParameterValue(950)},
    {"ir_debounce_ms", rclcpp::ParameterValue(4)},
    {"sonar_stop_mm", rclcpp::ParameterValue(60)},
    {"servo_center", rclcpp::ParameterValue(90)},
    {"servo_sign", rclcpp::ParameterValue(1)},
    {"creep_pwm", rclcpp::ParameterValue(130)},
    {"vbat_low_mv", rclcpp::ParameterValue(6800)},
    {"vbat_crit_mv", rclcpp::ParameterValue(6200)},
    {"max_pwm", rclcpp::ParameterValue(255)},
    {"corner_dark_level", rclcpp::ParameterValue(1)},
  };
  return p;
}

const std::vector<std::pair<std::string, double>> & modelParams()
{
  static const std::vector<std::pair<std::string, double>> p = {
    {"left_deadband", 60.0},
    {"left_gain", 0.0022},
    {"right_deadband", 60.0},
    {"right_gain", 0.0022},
    {"track_width", 0.20},
    {"turn_boost_pwm", 25.0},
  };
  return p;
}

bool isModelParam(const std::string & name)
{
  if (name == "max_pwm") {return true;}
  for (const auto & [n, _] : modelParams()) {
    if (n == name) {return true;}
  }
  return false;
}

}  // namespace

class BaseBridge : public rclcpp::Node
{
public:
  BaseBridge()
  : Node("base_bridge"), steady_(RCL_STEADY_TIME)
  {
    port_name_ = declare_parameter("port", "/dev/elegoo");
    baud_ = static_cast<int>(declareInt(*this, "baud", 115200));
    reconnect_period_ = declareNumber(*this, "reconnect_period", 1.0);
    const double control_rate = declareNumber(*this, "control_rate", 50.0);
    cmd_timeout_ = declareNumber(*this, "cmd_timeout", 0.3);
    telemetry_timeout_ = declareNumber(*this, "telemetry_timeout", 1.0);
    base_frame_ = declare_parameter("base_frame", "base_footprint");
    odom_frame_ = declare_parameter("odom_frame", "odom");
    sonar_frame_ = declare_parameter("sonar_frame", "sonar_link");
    sonar_parent_ = declare_parameter("sonar_parent_frame", "sonar_mount");
    sonar_fov_ = declareNumber(*this, "sonar_fov", 0.26);
    sonar_min_ = declareNumber(*this, "sonar_min_range", 0.03);
    sonar_max_ = declareNumber(*this, "sonar_max_range", 2.0);
    // Nav2's RangeSensorLayer clears only on range == max_range and ignores inf
    no_echo_as_max_ = declare_parameter("no_echo_as_max_range", true);
    sweep_center_ = static_cast<int>(declareInt(*this, "sweep_center_deg", 0));
    sweep_half_ = static_cast<int>(declareInt(*this, "sweep_half_width_deg", 45));
    sweep_step_ = static_cast<int>(declareInt(*this, "sweep_step_deg", 15));
    sweep_follow_ = declare_parameter("sweep_follow_turns", true);
    sweep_turn_gain_ = declareNumber(*this, "sweep_turn_gain_deg", 30.0);  // deg per rad/s
    yaw_feedback_ = declare_parameter("yaw_feedback", true);
    yaw_kp_ = declareNumber(*this, "yaw_kp", 1.5);
    yaw_ki_ = declareNumber(*this, "yaw_ki", 3.0);
    yaw_i_limit_ = declareNumber(*this, "yaw_i_limit", 0.4);
    yaw_out_limit_ = declareNumber(*this, "yaw_out_limit", 1.0);
    imu_timeout_ = declareNumber(*this, "imu_timeout", 0.1);
    // auto: the gyro when imu/data is live, else odometry/filtered; or imu, odom, none
    yaw_source_ = declare_parameter("yaw_feedback_source", "auto");
    // gains without a gyro, on the lidar's turn rate (see HeadingCorrection)
    yaw_kp_odom_ = declareNumber(*this, "yaw_kp_odom", 0.0);
    yaw_ki_odom_ = declareNumber(*this, "yaw_ki_odom", 0.5);
    odom_timeout_ = declareNumber(*this, "odom_timeout", 0.3);
    // Open-loop PWM is a poor speed sensor (deadband, battery, floor, lag), so
    // this prior is weak: it only matters when the lidar can't tell (a long
    // featureless corridor), where laser_odometry reports a huge covariance.
    vx_std_base_ = declareNumber(*this, "odom_vx_std_base", 0.10);
    vx_std_scale_ = declareNumber(*this, "odom_vx_std_scale", 0.5);
    vy_std_ = declareNumber(*this, "odom_vy_std", 0.05);
    for (const auto & [name, def] : firmwareParams()) {
      fw_values_[name] = static_cast<int>(asInt(declareLoose(*this, name, def)));
    }
    for (const auto & [name, def] : modelParams()) {
      model_values_[name] = declareNumber(*this, name, def);
    }
    model_values_["max_pwm"] = fw_values_["max_pwm"];
    params_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & p) {return onParams(p);});
    buildModel();

    state_pub_ = create_publisher<scout_interfaces::msg::BaseState>("base/state", 10);
    range_pub_ = create_publisher<sensor_msgs::msg::Range>("sonar/range", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("base/odom_cmd", 10);
    battery_pub_ = create_publisher<sensor_msgs::msg::BatteryState>("base/battery", 1);
    tf_pub_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        v_cmd_ = m->linear.x;
        w_cmd_ = m->angular.z;
        last_cmd_ = mono();
      });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu/data", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        gyro_z_ = m->angular_velocity.z;
        last_imu_ = mono();
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odometry/filtered", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        odom_w_ = m->twist.twist.angular.z;
        last_odom_ = mono();
      });
    override_sub_ = create_subscription<std_msgs::msg::Float32>(
      "base/ir_override", 10, [this](std_msgs::msg::Float32::ConstSharedPtr m) {
        write(proto::overrideCommand(static_cast<int>(std::max(0.0f, m->data) * 1000)));
      });
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "base/estop", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        write(proto::estopCommand(m->data));
        RCLCPP_WARN(get_logger(), "e-stop %s", m->data ? "ON" : "released");
      });
    sweep_sub_ = create_subscription<std_msgs::msg::Int16MultiArray>(
      "base/sonar_sweep", 10, [this](std_msgs::msg::Int16MultiArray::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (m->data.size() == 3) {
          sweep_override_ = std::array<int, 3>{m->data[0], m->data[1], m->data[2]};
        } else {
          sweep_override_.reset();
        }
        updateSweep();
      });
    raw_sub_ = create_subscription<std_msgs::msg::Int16MultiArray>(
      "base/raw_pwm", 10, [this](std_msgs::msg::Int16MultiArray::ConstSharedPtr m) {
        if (m->data.size() != 2) {return;}
        std::lock_guard<std::mutex> lock(mutex_);
        raw_pwm_ = {m->data[0], m->data[1]};
        last_raw_ = mono();
      });

    last_control_ = mono();
    reader_ = std::thread([this]() {readerLoop();});
    control_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / control_rate), [this]() {controlStep();});
    sweep_timer_ = create_wall_timer(std::chrono::milliseconds(250), [this]() {
          std::lock_guard<std::mutex> lock(mutex_);
          updateSweep();
        });
    RCLCPP_INFO(get_logger(), "waiting for the Uno on %s", port_name_.c_str());
  }

  ~BaseBridge() override
  {
    {
      std::lock_guard<std::mutex> lock(stop_mutex_);
      stop_ = true;
    }
    stop_cv_.notify_all();
    if (reader_.joinable()) {reader_.join();}
    write(proto::motorCommand(0, 0));  // the Uno's watchdog would stop it anyway
    std::lock_guard<std::mutex> lock(port_mutex_);
    port_.close();
  }

private:
  // ---------------------------------------------------------------- parameters

  // Uses the cached values: get_parameter() here could deadlock against
  // rclcpp's parameter lock, which is held while onParams() runs.
  void buildModel()
  {
    auto & v = model_values_;
    MotorModel m;
    m.left = SideModel{v["left_deadband"], v["left_gain"]};
    m.right = SideModel{v["right_deadband"], v["right_gain"]};
    m.track_width = v["track_width"];
    m.max_pwm = static_cast<int>(std::lround(v["max_pwm"]));
    m.turn_boost_pwm = v["turn_boost_pwm"];
    model_ = m;
    heading_ = HeadingCorrection({yaw_kp_, yaw_ki_}, {yaw_kp_odom_, yaw_ki_odom_}, yaw_i_limit_,
      yaw_out_limit_);
  }

  rcl_interfaces::msg::SetParametersResult onParams(const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & prm : params) {
      const bool fw = !proto::configKey(prm.get_name()).empty();
      if ((fw || isModelParam(prm.get_name())) &&
        prm.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER &&
        prm.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE &&
        prm.get_type() != rclcpp::ParameterType::PARAMETER_BOOL)
      {
        result.successful = false;
        result.reason = prm.get_name() + " must be a number";
        return result;
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    bool model_changed = false;
    for (const auto & prm : params) {
      const std::string key = proto::configKey(prm.get_name());
      if (!key.empty()) {
        const int value = static_cast<int>(asInt(prm.get_parameter_value()));
        fw_values_[prm.get_name()] = value;
        if (connected()) {write(proto::configCommand(key, value));}
      }
      if (isModelParam(prm.get_name())) {
        model_values_[prm.get_name()] = asDouble(prm.get_parameter_value());
        model_changed = true;
      }
    }
    if (model_changed) {buildModel();}
    return result;
  }

  // ---------------------------------------------------------------- serial link

  bool connected() const
  {
    return hello_.has_value() && mono() - last_telemetry_ < telemetry_timeout_;
  }

  void write(const std::string & data)
  {
    std::lock_guard<std::mutex> lock(port_mutex_);
    if (!port_.isOpen()) {return;}
    try {
      port_.write(data);
    } catch (const SerialError & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), steady_, 5000, "serial write failed: %s", e.what());
    }
  }

  bool waitStop(double seconds)
  {
    std::unique_lock<std::mutex> lock(stop_mutex_);
    return stop_cv_.wait_for(lock, std::chrono::duration<double>(seconds), [this]() {
               return stop_;
             });
  }

  bool stopping()
  {
    std::lock_guard<std::mutex> lock(stop_mutex_);
    return stop_;
  }

  bool openPort()
  {
    {
      std::lock_guard<std::mutex> lock(port_mutex_);
      try {
        port_.open(port_name_, baud_, true);
      } catch (const SerialError & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), steady_, 10000, "cannot open %s", e.what());
        return false;
      }
      port_.flushInput();
    }
    std::lock_guard<std::mutex> lock(mutex_);
    hello_.reset();
    last_telemetry_ = mono();  // grace period while the Uno boots
    last_query_ = 0.0;
    RCLCPP_INFO(get_logger(), "opened %s; the Uno resets now, ~2 s", port_name_.c_str());
    return true;
  }

  void closePort(const std::string & why)
  {
    RCLCPP_ERROR(get_logger(), "lost the Uno: %s", why.c_str());
    std::lock_guard<std::mutex> lock(mutex_);
    {
      std::lock_guard<std::mutex> plock(port_mutex_);
      port_.close();
    }
    hello_.reset();
    sweep_sent_.reset();
  }

  void readerLoop()
  {
    proto::LineAssembler assembler;
    char buf[256];
    while (!stopping()) {
      bool open;
      {
        std::lock_guard<std::mutex> lock(port_mutex_);
        open = port_.isOpen();
      }
      if (!open) {
        if (!openPort()) {
          waitStop(reconnect_period_);
          continue;
        }
        assembler = proto::LineAssembler();
      }
      const double now = mono();
      bool have_hello, telemetry_late, hello_late;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        have_hello = hello_.has_value();
        if (!have_hello && now - last_query_ > 0.5) {
          last_query_ = now;
          write(proto::queryCommand());
        }
        telemetry_late = have_hello && now - last_telemetry_ > telemetry_timeout_;
        hello_late = !have_hello && now - last_telemetry_ > 6.0;
      }
      if (telemetry_late) {
        char why[64];
        std::snprintf(why, sizeof(why), "no telemetry for %.1f s", telemetry_timeout_);
        closePort(why);
        continue;
      }
      if (hello_late) {
        closePort("no hello from the Uno (wrong port? Bluetooth module plugged in?)");
        waitStop(reconnect_period_);
        continue;
      }
      size_t n = 0;
      try {
        // only this thread opens and closes the port, so reading needs no lock
        n = port_.read(buf, sizeof(buf), 50);
      } catch (const SerialError & e) {
        if (stopping()) {return;}
        closePort(e.what());
        continue;
      }
      if (n == 0) {continue;}
      for (const auto & line : assembler.feed(buf, n)) {
        proto::Message msg;
        try {
          msg = proto::parseLine(line);
        } catch (const proto::ProtocolError & e) {
          RCLCPP_WARN_THROTTLE(get_logger(), steady_, 5000, "bad frame: %s", e.what());
          continue;
        }
        handle(msg);
      }
    }
  }

  void handle(const proto::Message & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (const auto * t = std::get_if<proto::Telemetry>(&msg)) {
      last_telemetry_ = mono();
      if (hello_) {publishTelemetry(*t);}
    } else if (const auto * s = std::get_if<proto::SonarReading>(&msg)) {
      if (hello_) {publishSonar(*s);}
    } else if (const auto * h = std::get_if<proto::Hello>(&msg)) {
      onHello(*h);
    } else if (const auto * k = std::get_if<proto::ConfigEcho>(&msg)) {
      RCLCPP_DEBUG(get_logger(), "firmware %s=%d", k->key.c_str(), k->value);
    } else if (const auto * w = std::get_if<proto::McuWarning>(&msg)) {
      RCLCPP_WARN_THROTTLE(get_logger(), steady_, 5000, "Uno: %s", w->text().c_str());
    }
  }

  void onHello(const proto::Hello & hello)
  {
    if (hello.protocol != proto::kProtocolVersion) {
      RCLCPP_ERROR(get_logger(),
        "firmware speaks protocol %d, this driver %d: reflash firmware/scout_uno",
        hello.protocol, proto::kProtocolVersion);
    }
    std::string kit = "profile " + std::to_string(hello.profile);
    if (hello.profile == 3) {kit = "V2/V3 (L298N, digital IR)";}
    if (hello.profile == 4) {kit = "V4 (TB6612, analog IR)";}
    const bool first = !hello_.has_value();
    hello_ = hello;
    last_telemetry_ = mono();
    for (const auto & [name, key] : proto::configKeys()) {
      write(proto::configCommand(key, fw_values_[name]));
    }
    sweep_sent_.reset();
    updateSweep();
    if (first) {
      RCLCPP_INFO(get_logger(), "Uno firmware %s, kit %s%s%s", hello.version.c_str(),
        kit.c_str(), hello.has_vbat ? ", battery sense" : "",
        hello.corner_ir ? ", corner drop sensors" : "");
    }
  }

  // ---------------------------------------------------------------- publishing

  void publishTelemetry(const proto::Telemetry & t)
  {
    const auto stamp = now();
    scout_interfaces::msg::BaseState st;
    st.header.stamp = stamp;
    st.header.frame_id = base_frame_;
    for (int i = 0; i < proto::kNumIr; ++i) {
      st.ir_raw[i] = static_cast<uint16_t>(std::clamp(t.ir_raw[i], 0, 65535));
      st.ir_class[i] = t.ir_class[i];
    }
    st.flags = t.flags;
    st.pwm_left = static_cast<int16_t>(t.pwm_left);
    st.pwm_right = static_cast<int16_t>(t.pwm_right);
    st.battery_voltage = t.vbat_mv > 0 ? t.vbat_mv / 1000.0f :
      std::numeric_limits<float>::quiet_NaN();
    st.mcu_ms = static_cast<uint32_t>(t.mcu_ms);
    st.corner_sensors = hello_->corner_ir;
    st.connected = true;
    state_pub_->publish(st);

    const auto [v, w] = model_.twistForPwm(t.pwm_left, t.pwm_right);
    nav_msgs::msg::Odometry od;
    od.header.stamp = stamp;
    od.header.frame_id = odom_frame_;
    od.child_frame_id = base_frame_;
    od.twist.twist.linear.x = v;
    od.twist.twist.angular.z = w;
    const double vx_std = vx_std_base_ + vx_std_scale_ * std::abs(v);
    od.twist.covariance[0] = vx_std * vx_std;
    od.twist.covariance[7] = vy_std_ * vy_std_;  // wheels don't slide sideways (much)
    od.twist.covariance[14] = od.twist.covariance[21] = od.twist.covariance[28] = 1e3;
    od.twist.covariance[35] = 1.0;  // the lidar measures yaw rate better; PWM only hints
    for (int i = 0; i < 36; i += 7) {od.pose.covariance[i] = 1e3;}
    odom_pub_->publish(od);

    const double t_now = mono();
    if (hello_->has_vbat && t.vbat_mv > 0 && t_now - last_battery_pub_ > 1.0) {
      last_battery_pub_ = t_now;
      sensor_msgs::msg::BatteryState b;
      b.header.stamp = stamp;
      b.voltage = t.vbat_mv / 1000.0f;
      b.percentage = std::clamp((b.voltage - 6.6f) / (8.4f - 6.6f), 0.0f, 1.0f);
      b.present = true;
      b.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LION;
      battery_pub_->publish(b);
    }
  }

  void publishSonar(const proto::SonarReading & s)
  {
    const auto stamp = now();
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = sonar_parent_;
    tf.child_frame_id = sonar_frame_;
    tf.transform.rotation.z = std::sin(0.5 * s.angle_rad);
    tf.transform.rotation.w = std::cos(0.5 * s.angle_rad);
    tf_pub_->sendTransform(tf);

    sensor_msgs::msg::Range r;
    r.header.stamp = stamp;
    r.header.frame_id = sonar_frame_;
    r.radiation_type = sensor_msgs::msg::Range::ULTRASOUND;
    r.field_of_view = static_cast<float>(sonar_fov_);
    r.min_range = static_cast<float>(sonar_min_);
    r.max_range = static_cast<float>(sonar_max_);
    if (!s.range_m || *s.range_m >= sonar_max_) {
      r.range = no_echo_as_max_ ? static_cast<float>(sonar_max_) :
        std::numeric_limits<float>::infinity();
    } else {
      r.range = static_cast<float>(std::max(*s.range_m, sonar_min_));
    }
    range_pub_->publish(r);
  }

  // ---------------------------------------------------------------- commands

  void controlStep()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double t = mono();
    const double dt = std::min(0.1, t - last_control_);
    last_control_ = t;
    if (!connected()) {
      heading_.reset();
      return;
    }
    if (t - last_raw_ < cmd_timeout_) {
      heading_.reset();
      write(proto::motorCommand(raw_pwm_[0], raw_pwm_[1]));
      return;
    }
    double v = v_cmd_, w = w_cmd_;
    if (t - last_cmd_ > cmd_timeout_) {v = w = 0.0;}
    if (std::abs(v) <= 0.02 && std::abs(w) <= 0.05) {
      heading_.stopped();
      write(proto::motorCommand(0, 0));
      return;
    }
    std::optional<double> gyro_w, lidar_w;
    if (yaw_feedback_ && t - last_imu_ < imu_timeout_ &&
      (yaw_source_ == "auto" || yaw_source_ == "imu"))
    {
      gyro_w = gyro_z_;
    }
    if (yaw_feedback_ && t - last_odom_ < odom_timeout_ &&
      (yaw_source_ == "auto" || yaw_source_ == "odom"))
    {
      lidar_w = odom_w_;
    }
    const auto [pl, pr] = model_.pwmForTwist(v, heading_.update(v, w, gyro_w, lidar_w, dt));
    write(proto::motorCommand(pl, pr));
  }

  // Called with mutex_ held.
  void updateSweep()
  {
    if (!connected() && !hello_) {return;}
    std::array<int, 3> want;
    if (sweep_override_) {
      want = *sweep_override_;
    } else {
      double center = sweep_center_;
      if (sweep_follow_ && v_cmd_ > 0.02) {
        // look where the robot is turning toward
        center += std::clamp(sweep_turn_gain_ * w_cmd_, -35.0, 35.0);
      }
      want = {static_cast<int>(std::round(center / 5.0) * 5), sweep_half_, sweep_step_};
    }
    if (sweep_sent_ && std::abs(want[0] - (*sweep_sent_)[0]) < 10 &&
      want[1] == (*sweep_sent_)[1] && want[2] == (*sweep_sent_)[2])
    {
      return;
    }
    write(proto::sonarSweep(want[0], want[1], want[2]));
    sweep_sent_ = want;
  }

  // parameters
  std::string port_name_;
  int baud_;
  double reconnect_period_, cmd_timeout_, telemetry_timeout_;
  std::string base_frame_, odom_frame_, sonar_frame_, sonar_parent_;
  double sonar_fov_, sonar_min_, sonar_max_;
  bool no_echo_as_max_;
  int sweep_center_, sweep_half_, sweep_step_;
  bool sweep_follow_;
  double sweep_turn_gain_;
  bool yaw_feedback_;
  double yaw_kp_, yaw_ki_, yaw_i_limit_, yaw_out_limit_, imu_timeout_;
  std::string yaw_source_;
  double yaw_kp_odom_, yaw_ki_odom_, odom_timeout_;
  double vx_std_base_, vx_std_scale_, vy_std_;

  rclcpp::Clock steady_;  // for throttled logs (sim time may stand still)
  std::map<std::string, int> fw_values_;        // firmware settings, by parameter name
  std::map<std::string, double> model_values_;  // motor model, by parameter name
  MotorModel model_;
  HeadingCorrection heading_{{1.5, 3.0}, {0.0, 0.5}, 0.4, 1.0};

  rclcpp::Publisher<scout_interfaces::msg::BaseState>::SharedPtr state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr override_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr sweep_sub_, raw_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_, sweep_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr params_cb_;

  std::mutex mutex_;
  std::optional<proto::Hello> hello_;
  double last_telemetry_ = 0.0;
  double last_query_ = 0.0;
  double last_battery_pub_ = 0.0;
  double v_cmd_ = 0.0, w_cmd_ = 0.0, last_cmd_ = 0.0;
  std::array<int, 2> raw_pwm_{0, 0};
  double last_raw_ = 0.0;
  double gyro_z_ = 0.0, last_imu_ = 0.0;
  double odom_w_ = 0.0, last_odom_ = 0.0;
  std::optional<std::array<int, 3>> sweep_override_;
  std::optional<std::array<int, 3>> sweep_sent_;
  double last_control_ = 0.0;

  std::mutex port_mutex_;
  SerialPort port_;

  std::mutex stop_mutex_;
  std::condition_variable stop_cv_;
  bool stop_ = false;
  std::thread reader_;
};

}  // namespace scout_base

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<scout_base::BaseBridge>();
    rclcpp::spin(node);
  }  // the destructor stops the wheels and closes the port
  rclcpp::shutdown();
  return 0;
}
