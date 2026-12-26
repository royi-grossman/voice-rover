// Whether a lidar sees through a place. No ROS in here.
#pragma once

#include <cmath>
#include <vector>

namespace rover_navigation
{

struct LidarView
{
  double x, y, yaw;  // where it was during the scan
  double angle_min, angle_step, range_min;
  std::vector<float> ranges;  // infinite: nothing there

  /// True if every ray through the square of this size around (at_x, at_y) goes on `beyond` metres.
  bool sees_through(double at_x, double at_y, double size, double beyond) const
  {
    const double distance = std::hypot(at_x - x, at_y - y);
    if (distance <= range_min + size || ranges.empty() || angle_step <= 0.0) {
      return false;
    }
    const double middle = std::atan2(at_y - y, at_x - x) - yaw - angle_min;
    const double half = std::atan2(0.71 * size, distance) + angle_step;  // a ray to spare per side
    const int count = static_cast<int>(ranges.size());
    const int turn = static_cast<int>(std::lround(2.0 * M_PI / angle_step));
    const int first = static_cast<int>(std::floor((middle - half) / angle_step));
    const int last = static_cast<int>(std::ceil((middle + half) / angle_step));
    for (int ray = first; ray <= last; ++ray) {
      const int index = ((ray % turn) + turn) % turn;
      // Also false for "not a number", and for what is not measured at all.
      if (index >= count || !(ranges[index] > distance + beyond)) {
        return false;
      }
    }
    return true;
  }
};

}  // namespace rover_navigation
