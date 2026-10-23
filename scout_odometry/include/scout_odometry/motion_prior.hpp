// What the robot probably did between two lidar scans, with no wheel encoders.
//
// The base is the measured velocity, smoothed. On top of it goes the change in
// the commanded velocity since the interval that measurement describes (the
// PWM the Uno reports applying, through the motor model), so a turn or a stop
// shows up before the lidar has seen it. A gyro, when the robot has one,
// replaces the predicted turn rate outright.
//
// Why smoothed: deskewing a scan with the last raw estimate feeds back on
// itself. A slightly high turn rate skews the next scan one way, its match
// comes out low, and so on, flipping sign every scan and growing until a match
// fails (seen in simulation without a gyro). Forward speed had the same
// problem with sideways velocity, which is why the model has none.
#ifndef SCOUT_ODOMETRY__MOTION_PRIOR_HPP_
#define SCOUT_ODOMETRY__MOTION_PRIOR_HPP_

#include <optional>

namespace scout_odometry
{

struct Rates
{
  double v = 0.0;  // forward, m/s
  double w = 0.0;  // turn, rad/s
};

class MotionPrior
{
public:
  explicit MotionPrior(double smoothing = 0.4, double decay = 0.8)
  : alpha_(smoothing), decay_(decay) {}

  // Expected rates over an interval, given the command and gyro over it.
  Rates predict(const std::optional<Rates> & cmd, const std::optional<double> & gyro) const
  {
    Rates r = rates_;
    if (cmd && ref_) {
      r.v += cmd->v - ref_->v;
      r.w += cmd->w - ref_->w;
    }
    if (gyro) {r.w = *gyro;}
    return r;
  }

  // After a scan: what the match measured over the interval (empty if the
  // match failed), and the command and gyro over the same interval.
  void update(
    const std::optional<Rates> & measured, const std::optional<Rates> & cmd,
    const std::optional<double> & gyro)
  {
    if (measured) {
      rates_.v += alpha_ * (measured->v - rates_.v);
      rates_.w += alpha_ * (measured->w - rates_.w);
    } else {
      rates_.v *= decay_;
      rates_.w *= decay_;
    }
    if (gyro) {rates_.w = *gyro;}
    // the command, smoothed alike, that the smoothed rates correspond to
    if (cmd) {
      if (ref_) {
        ref_->v += alpha_ * (cmd->v - ref_->v);
        ref_->w += alpha_ * (cmd->w - ref_->w);
      } else {
        ref_ = cmd;
      }
    } else {
      ref_.reset();
    }
  }

  const Rates & rates() const {return rates_;}

private:
  double alpha_, decay_;
  Rates rates_;
  std::optional<Rates> ref_;
};

}  // namespace scout_odometry

#endif  // SCOUT_ODOMETRY__MOTION_PRIOR_HPP_
