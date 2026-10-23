#include "scout_base/motor_model.hpp"

#include <algorithm>
#include <cmath>

namespace scout_base
{

double SideModel::pwmFor(double speed, double extra_deadband) const
{
  if (std::abs(speed) < 1e-4) {return 0.0;}
  return std::copysign(deadband + extra_deadband + std::abs(speed) / gain, speed);
}

double SideModel::speedFor(double pwm) const
{
  const double mag = std::abs(pwm) - deadband;
  if (mag <= 0.0) {return 0.0;}
  return std::copysign(mag * gain, pwm);
}

std::pair<double, double> MotorModel::wheelSpeeds(double v, double w) const
{
  const double half = 0.5 * track_width * w;
  return {v - half, v + half};
}

std::pair<int, int> MotorModel::pwmForTwist(double v, double w) const
{
  const auto [vl, vr] = wheelSpeeds(v, w);
  const double boost = (std::abs(v) < 0.03 && std::abs(w) > 0.05) ? turn_boost_pwm : 0.0;
  double pl = left.pwmFor(vl, boost);
  double pr = right.pwmFor(vr, boost);
  // Saturate both sides by the same factor so the turn radius survives.
  const double peak = std::max(std::abs(pl), std::abs(pr));
  if (peak > max_pwm) {
    const double scale = max_pwm / peak;
    pl *= scale;
    pr *= scale;
  }
  return {static_cast<int>(std::lround(pl)), static_cast<int>(std::lround(pr))};
}

std::pair<double, double> MotorModel::twistForPwm(double pwm_left, double pwm_right) const
{
  const double vl = left.speedFor(pwm_left);
  const double vr = right.speedFor(pwm_right);
  return {0.5 * (vl + vr), (vr - vl) / track_width};
}

double MotorModel::maxSpeed() const
{
  return std::min(left.speedFor(max_pwm), right.speedFor(max_pwm));
}

double YawRateController::update(double w_cmd, double w_meas, double dt)
{
  const double err = w_cmd - w_meas;
  integral_ = std::clamp(integral_ + err * dt, -i_limit_, i_limit_);
  const double corr = std::clamp(kp_ * err + ki_ * integral_, -out_limit_, out_limit_);
  return w_cmd + corr;
}

double HeadingCorrection::update(
  double v, double w_cmd, std::optional<double> gyro_w, std::optional<double> lidar_w, double dt)
{
  if (gyro_w) {return gyro_.update(w_cmd, *gyro_w, dt);}
  gyro_.reset();
  if (lidar_w) {
    YawRateController & trim = std::abs(v) < 0.03 ? spinning_ : straight_;
    return trim.update(w_cmd, *lidar_w, dt);
  }
  return w_cmd;
}

void HeadingCorrection::reset()
{
  gyro_.reset();
  straight_.reset();
  spinning_.reset();
}

}  // namespace scout_base
