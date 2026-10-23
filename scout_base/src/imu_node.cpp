// IMU on the Pi's I2C bus -> sensor_msgs/Imu on imu/data (no orientation).
//
// Only the gyro matters much here: it is the robot's best yaw-rate sensor (used
// by base_bridge's heading loop and by the EKF). Its bias is measured at startup
// and then re-estimated whenever the motors are off ("zero-velocity update"),
// because a cheap MEMS gyro's bias drifts with temperature.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "scout_base/imu_drivers.hpp"
#include "scout_base/param_utils.hpp"
#include "scout_interfaces/msg/base_state.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace scout_base
{

namespace
{

double mono()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

class ImuNode : public rclcpp::Node
{
public:
  ImuNode()
  : Node("imu_node"), steady_(RCL_STEADY_TIME)
  {
    const int bus_num = static_cast<int>(declareInt(*this, "i2c_bus", 1));
    const int address = static_cast<int>(declareInt(*this, "address", 0));  // 0: probe 0x68, 0x69
    rate_ = declareNumber(*this, "rate_hz", 100.0);
    frame_ = declare_parameter("frame_id", "imu_link");
    const int gyro_dps = static_cast<int>(declareInt(*this, "gyro_range_dps", 500));
    const int accel_g = static_cast<int>(declareInt(*this, "accel_range_g", 4));
    const int dlpf = static_cast<int>(declareInt(*this, "dlpf", 3));
    calib_s_ = declareNumber(*this, "calibration_seconds", 2.0);
    zupt_alpha_ = declareNumber(*this, "zupt_alpha", 0.002);
    gyro_std_ = declareNumber(*this, "gyro_noise_std", 0.015);
    accel_std_ = declareNumber(*this, "accel_noise_std", 0.15);

    bus_ = std::make_unique<I2cBus>(bus_num);
    std::string desc;
    imu_ = openImu(*bus_, address, rate_, gyro_dps, accel_g, dlpf, desc);
    RCLCPP_INFO(get_logger(), "IMU: %s on /dev/i2c-%d", desc.c_str(), bus_num);

    calibrate();
    base_sub_ = create_subscription<scout_interfaces::msg::BaseState>(
      "base/state", 10, [this](scout_interfaces::msg::BaseState::ConstSharedPtr m) {
        const bool idle = m->pwm_left == 0 && m->pwm_right == 0;
        if (!idle) {
          motors_idle_since_.reset();
        } else if (!motors_idle_since_) {
          motors_idle_since_ = mono();
        }
      });
    pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_), [this]() {tick();});
  }

private:
  // Average the gyro while the robot sits still; retry if it moves.
  void calibrate()
  {
    for (int attempt = 0; attempt < 5 && rclcpp::ok(); ++attempt) {
      int n = 0;
      std::array<double, 3> s{}, s2{};
      const double end = mono() + calib_s_;
      while (mono() < end) {
        ImuSample smp;
        try {
          smp = imu_->read();
        } catch (const I2cError &) {
          continue;
        }
        ++n;
        for (int i = 0; i < 3; ++i) {
          s[i] += smp.gyro[i];
          s2[i] += smp.gyro[i] * smp.gyro[i];
        }
        std::this_thread::sleep_for(std::chrono::duration<double>(1.0 / rate_));
      }
      if (n < 10) {continue;}
      std::array<double, 3> mean;
      double max_std = 0.0;
      for (int i = 0; i < 3; ++i) {
        mean[i] = s[i] / n;
        max_std = std::max(max_std, std::sqrt(std::max(0.0, s2[i] / n - mean[i] * mean[i])));
      }
      if (max_std < 0.02) {
        bias_ = mean;
        RCLCPP_INFO(get_logger(), "gyro bias %.4f %.4f %.4f rad/s (std %.4f)",
          mean[0], mean[1], mean[2], max_std);
        return;
      }
      RCLCPP_WARN(get_logger(), "robot moved during gyro calibration, retrying");
    }
    RCLCPP_ERROR(get_logger(), "gyro calibration failed; using zero bias");
  }

  void tick()
  {
    ImuSample smp;
    try {
      smp = imu_->read();
    } catch (const I2cError & e) {
      ++errors_;
      RCLCPP_WARN_THROTTLE(get_logger(), steady_, 5000, "I2C read failed (%d): %s",
        errors_, e.what());
      return;
    }
    const auto & g = smp.gyro;
    // Zero-velocity update: motors off for a second and no rotation sensed.
    if (motors_idle_since_ && mono() - *motors_idle_since_ > 1.0) {
      double mag2 = 0.0;
      for (int i = 0; i < 3; ++i) {mag2 += (g[i] - bias_[i]) * (g[i] - bias_[i]);}
      if (std::sqrt(mag2) < 0.05) {
        for (int i = 0; i < 3; ++i) {bias_[i] = (1 - zupt_alpha_) * bias_[i] + zupt_alpha_ * g[i];}
      }
    }
    sensor_msgs::msg::Imu m;
    m.header.stamp = now();
    m.header.frame_id = frame_;
    m.orientation_covariance[0] = -1.0;  // no orientation estimate
    m.angular_velocity.x = g[0] - bias_[0];
    m.angular_velocity.y = g[1] - bias_[1];
    m.angular_velocity.z = g[2] - bias_[2];
    m.linear_acceleration.x = smp.accel[0];
    m.linear_acceleration.y = smp.accel[1];
    m.linear_acceleration.z = smp.accel[2];
    const double gv = gyro_std_ * gyro_std_, av = accel_std_ * accel_std_;
    m.angular_velocity_covariance = {gv, 0.0, 0.0, 0.0, gv, 0.0, 0.0, 0.0, gv};
    m.linear_acceleration_covariance = {av, 0.0, 0.0, 0.0, av, 0.0, 0.0, 0.0, av};
    pub_->publish(m);
  }

  double rate_, calib_s_, zupt_alpha_, gyro_std_, accel_std_;
  std::string frame_;
  rclcpp::Clock steady_;
  std::unique_ptr<I2cBus> bus_;
  std::unique_ptr<ImuDriver> imu_;
  std::array<double, 3> bias_{0.0, 0.0, 0.0};
  std::optional<double> motors_idle_since_;
  int errors_ = 0;
  rclcpp::Subscription<scout_interfaces::msg::BaseState>::SharedPtr base_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace scout_base

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<scout_base::ImuNode>());
  } catch (const std::exception & e) {
    // no IMU, or bad settings: say why instead of an abort() backtrace
    RCLCPP_FATAL(rclcpp::get_logger("imu_node"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
