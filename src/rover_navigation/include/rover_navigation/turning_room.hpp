#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace rover_navigation
{

/// Where the lidar sits in the robot's frame. The robot turns about the origin of that frame.
struct Mount
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

/// Whether at least `min_points` readings of a scan lie within `radius` of the turning axis.
/// Readings below `range_min` (or not finite) are none.
[[nodiscard]] inline bool crowded(
  const std::vector<float> & ranges, double angle_min, double angle_increment, double range_min,
  const Mount & mount, double radius, int min_points)
{
  int inside = 0;
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double range = ranges[i];
    if (!std::isfinite(range) || range < range_min) {continue;}
    const double angle = mount.yaw + angle_min + static_cast<double>(i) * angle_increment;
    const double x = mount.x + range * std::cos(angle);
    const double y = mount.y + range * std::sin(angle);
    if (std::hypot(x, y) < radius && ++inside >= min_points) {return true;}
  }
  return false;
}

/// Distance from a robot, a rectangle around its origin, to the nearest reading, if it stood
/// `ahead` metres further forward than now. Infinite without a reading.
[[nodiscard]] inline double room_at(
  const std::vector<float> & ranges, double angle_min, double angle_increment, double range_min,
  const Mount & mount, double ahead, double half_length, double half_width)
{
  double nearest = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double range = ranges[i];
    if (!std::isfinite(range) || range < range_min) {continue;}
    const double angle = mount.yaw + angle_min + static_cast<double>(i) * angle_increment;
    const double x = std::abs(mount.x + range * std::cos(angle) - ahead) - half_length;
    const double y = std::abs(mount.y + range * std::sin(angle)) - half_width;
    nearest = std::min(nearest, std::hypot(std::max(x, 0.0), std::max(y, 0.0)));
  }
  return nearest;
}

}  // namespace rover_navigation
