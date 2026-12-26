#pragma once

#include <cmath>
#include <cstddef>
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

}  // namespace rover_navigation
