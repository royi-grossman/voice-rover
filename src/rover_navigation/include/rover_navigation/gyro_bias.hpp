// Learns the gyroscope's bias whenever the wheels stand still. ROS-free.
//
// SLAM takes no scans while the robot is parked, so nothing else corrects the heading then: a bias of
// 0.0008 rad/s turns the map by almost 3 degrees per minute of waiting for a command.
#pragma once

#include <algorithm>
#include <cmath>

namespace rover_navigation
{

struct GyroBiasParams
{
  double settle_time{0.5};    ///< s the wheels must have stood still before the gyro is trusted.
  double wheel_still{0.005};  ///< m/s and rad/s below which the wheels stand.
  double max_rate{0.02};      ///< rad/s; more than this is a robot being turned by hand.
  double memory{30.0};        ///< s of standing still that the estimate averages over.
};

class GyroBias
{
public:
  explicit GyroBias(GyroBiasParams params = {})
  : params_(params) {}

  void wheels(double linear, double angular, double now)
  {
    if (!still_ || std::hypot(linear, angular) >= params_.wheel_still) {still_since_ = now;}
    still_ = std::hypot(linear, angular) < params_.wheel_still;
  }

  /// The turn rate without its bias; zero while the robot stands.
  double correct(double rate, double now)
  {
    const double dt = std::clamp(now - last_, 0.0, 0.1);
    last_ = now;
    const double residual = rate - bias_;
    if (!still_ || now - still_since_ < params_.settle_time ||
      std::abs(residual) > params_.max_rate)
    {
      return residual;
    }
    stood_ = std::min(stood_ + dt, params_.memory);
    if (stood_ > 0.0) {bias_ += residual * dt / stood_;}
    return 0.0;
  }

  [[nodiscard]] double bias() const {return bias_;}

private:
  GyroBiasParams params_;
  double bias_{0.0};
  double stood_{0.0};
  double last_{0.0};
  double still_since_{0.0};
  bool still_{false};
};

}  // namespace rover_navigation
