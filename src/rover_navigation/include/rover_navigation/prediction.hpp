// Where a walking person will probably be, as costs on the floor. No ROS in here.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace rover_navigation
{

struct Walker
{
  double x, y;    // m, at the time the costs are for
  double vx, vy;  // m/s
};

struct PredictionSettings
{
  double horizon{3.0};     // s to look ahead
  double min_speed{0.25};  // m/s: slower people stand, and the range sensors see those by themselves
  double max_speed{1.5};   // m/s: a faster one is an error of the tracker
  double width{0.35};      // m, standard deviation beside the way they walk
  double widening{0.08};   // m that every second of looking ahead adds
  double cost{220.0};      // where they will be next, below 253: never an obstacle, only expensive
  double fading{0.5};      // share of the cost that is gone at the end of the horizon
};

/// The way of one person during the horizon, as costs that fall off to the sides.
class Prediction
{
public:
  Prediction(const Walker & walker, const PredictionSettings & settings)
  : from_(walker), settings_(settings), speed_(std::hypot(walker.vx, walker.vy))
  {
    walks_ = speed_ >= settings.min_speed && speed_ <= settings.max_speed;
  }

  bool walks() const {return walks_;}

  /// min x, min y, max x, max y of everything that costs anything
  std::array<double, 4> bounds() const
  {
    const double margin = 3.0 * width(settings_.horizon);
    const double x = from_.x + from_.vx * settings_.horizon;
    const double y = from_.y + from_.vy * settings_.horizon;
    return {std::min(from_.x, x) - margin, std::min(from_.y, y) - margin,
      std::max(from_.x, x) + margin, std::max(from_.y, y) + margin};
  }

  /// 0 far away and behind the person, who has left that place.
  uint8_t cost(double x, double y) const
  {
    if (!walks_) {
      return 0;
    }
    const double dx = x - from_.x, dy = y - from_.y;
    const double along = (dx * from_.vx + dy * from_.vy) / speed_;
    const double aside = (dy * from_.vx - dx * from_.vy) / speed_;
    // The nearest point of the way: before its start and past its end the distance counts in full.
    const double t = std::clamp(along / speed_, 0.0, settings_.horizon);
    const double beyond = along - t * speed_;
    const double sigma = width(t);
    const double squared = (aside * aside + beyond * beyond) / (sigma * sigma);
    if (squared > 9.0 || along < 0.0) {
      return 0;
    }
    const double fade = 1.0 - settings_.fading * t / settings_.horizon;
    return static_cast<uint8_t>(settings_.cost * fade * std::exp(-0.5 * squared));
  }

private:
  double width(double t) const {return settings_.width + settings_.widening * t;}

  Walker from_;
  PredictionSettings settings_;
  double speed_;
  bool walks_;
};

}  // namespace rover_navigation
