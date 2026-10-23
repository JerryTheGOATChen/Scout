// Open-loop model of the ELEGOO car's TT gear motors.
//
// The motors have no encoders, so the Pi turns a velocity into PWM with a
// calibrated model and corrects the turn rate in a loop (see YawRateController).
// Per side: wheel speed = gain * (|pwm| - deadband) above the deadband, else 0.
// `ros2 run scout_base motor_calibration` measures these numbers.
#ifndef SCOUT_BASE__MOTOR_MODEL_HPP_
#define SCOUT_BASE__MOTOR_MODEL_HPP_

#include <optional>
#include <utility>

namespace scout_base
{

struct SideModel
{
  double deadband = 60.0;  // PWM below which the wheels don't turn
  double gain = 0.0022;    // m/s per PWM above the deadband

  double pwmFor(double speed, double extra_deadband = 0.0) const;
  double speedFor(double pwm) const;
};

struct MotorModel
{
  SideModel left;
  SideModel right;
  double track_width = 0.20;   // effective: skid steer turns slower than the geometry says
  int max_pwm = 255;
  double turn_boost_pwm = 0.0;  // extra PWM to break static friction when spinning in place

  std::pair<double, double> wheelSpeeds(double v, double w) const;
  std::pair<int, int> pwmForTwist(double v, double w) const;
  std::pair<double, double> twistForPwm(double pwm_left, double pwm_right) const;
  double maxSpeed() const;
};

// PI on yaw rate. The measurement is a gyro when the robot has one, else the
// lidar odometry's turn rate.
//
// Without encoders the two sides of the car never run at quite the same
// speed, so an open-loop "straight" command curves. The measured turn rate
// corrects the commanded one.
class YawRateController
{
public:
  YawRateController(double kp, double ki, double i_limit, double out_limit)
  : kp_(kp), ki_(ki), i_limit_(i_limit), out_limit_(out_limit) {}

  void reset() {integral_ = 0.0;}
  double update(double w_cmd, double w_meas, double dt);

private:
  double kp_, ki_, i_limit_, out_limit_;
  double integral_ = 0.0;
};

// The turn-rate correction base_bridge applies on top of the motor model.
//
// With a gyro: a PI loop on its rate, reset whenever the robot stops.
// Without one (the stock car): the lidar odometry's turn rate is 10 Hz and
// ~0.17 s old, so a proportional term on it oscillates (it did in simulation).
// Only a slow integral runs, and it is kept between moves, because what it
// learns is the motors' left/right mismatch. Driving and turning in place
// mismatch differently, so each has its own trim.
class HeadingCorrection
{
public:
  struct Gains
  {
    double kp, ki;
  };

  HeadingCorrection(Gains gyro, Gains lidar, double i_limit, double out_limit)
  : gyro_(gyro.kp, gyro.ki, i_limit, out_limit),
    straight_(lidar.kp, lidar.ki, i_limit, out_limit),
    spinning_(lidar.kp, lidar.ki, i_limit, out_limit) {}

  // Corrected turn-rate command while moving. Pass whichever measurements
  // are fresh; with neither, the command passes through unchanged.
  double update(double v, double w_cmd, std::optional<double> gyro_w,
    std::optional<double> lidar_w, double dt);
  // The robot is stopped: forget the gyro loop's state, keep the trims.
  void stopped() {gyro_.reset();}
  // Lost the base (or someone bypassed the model): start over.
  void reset();

private:
  YawRateController gyro_, straight_, spinning_;
};

}  // namespace scout_base

#endif  // SCOUT_BASE__MOTOR_MODEL_HPP_
