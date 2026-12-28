// The motor that tilts the camera: which view is wanted, how long a turn takes, and since when the
// head has been at rest. ROS-free.
#pragma once

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <utility>

namespace rover_sensors
{

/// Whether the head stood still at a moment, from the positions its joint reports.
class Stillness
{
public:
  static constexpr double kStep = 0.002;   // rad between two reports that count as a movement
  static constexpr double kCalm = 0.05;    // s after the last movement

  void report(double time, double position)
  {
    if (time < time_) {*this = Stillness{};}  // a new simulation
    if (!known_ || std::abs(position - position_) > kStep) {
      moved_ = time;
      position_ = position;
    }
    known_ = true;
    time_ = time;
  }
  [[nodiscard]] double newest() const {return time_;}
  [[nodiscard]] double position() const {return position_;}
  /// Since when it is at rest.
  [[nodiscard]] double since() const {return moved_ + kCalm;}
  [[nodiscard]] bool still(double time) const {return known_ && time >= since();}

private:
  bool known_{false};
  double time_{-1.0};
  double position_{0.0};
  double moved_{0.0};
};

/// Seconds for a turn that starts and ends at rest along a cubic, whose peak speed is 1.5 times the
/// mean one and whose peak acceleration is 6 d / T^2.
[[nodiscard]] inline double turn_time(double angle, double speed, double acceleration)
{
  const double d = std::abs(angle);
  return std::max({0.1, 1.5 * d / speed, std::sqrt(6.0 * d / acceleration)});
}

/// The view somebody asked for, as long as they go on asking. Then the head returns to the first
/// view, "driving": a program that died must not leave the robot looking at its feet.
class Views
{
public:
  Views(std::map<std::string, double> tilts, std::string usual, double hold)
  : tilts_(std::move(tilts)), usual_(std::move(usual)), hold_(hold), view_(usual_) {}

  /// False for a view that does not exist.
  bool ask(const std::string & view, double time)
  {
    if (tilts_.count(view) == 0) {return false;}
    view_ = view;
    asked_ = time;
    return true;
  }
  [[nodiscard]] const std::string & wanted(double time)
  {
    if (time > asked_ + hold_ || time < asked_) {view_ = usual_;}
    return view_;
  }
  [[nodiscard]] double tilt(const std::string & view) const {return tilts_.at(view);}

private:
  std::map<std::string, double> tilts_;
  std::string usual_;
  double hold_;
  std::string view_;
  double asked_{0.0};
};

}  // namespace rover_sensors
