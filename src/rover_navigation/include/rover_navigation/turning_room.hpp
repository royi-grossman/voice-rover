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

/// Whether something as narrow as a leg, or two legs side by side, stands within `reach` of the robot,
/// a rectangle around its origin. It is at most `wide` and in front of what the scan shows beside it.
/// A table, a wall and a pile of boxes are wider. The scan goes all the way round.
[[nodiscard]] inline bool legs_near(
  const std::vector<float> & ranges, double angle_min, double angle_increment, double range_min,
  const Mount & mount, double half_length, double half_width, double reach, double wide = 0.35)
{
  constexpr double GAP = 0.1;  // m between two readings that belong to different things
  constexpr std::size_t LEAST = 3;  // readings
  struct Reading {double range, x, y;};
  const std::size_t n = ranges.size();
  std::vector<Reading> at(n);
  for (std::size_t i = 0; i < n; ++i) {
    const double range = std::isfinite(ranges[i]) && ranges[i] >= range_min ?
      ranges[i] : std::numeric_limits<double>::infinity();
    const double angle = mount.yaw + angle_min + static_cast<double>(i) * angle_increment;
    at[i] = {range, mount.x + range * std::cos(angle), mount.y + range * std::sin(angle)};
  }
  const auto begins = [&](std::size_t i) {
      const auto & a = at[(i + n - 1) % n], & b = at[i % n];
      return !std::isfinite(a.range) || !std::isfinite(b.range) ||
             std::hypot(a.x - b.x, a.y - b.y) >= GAP;
    };
  for (std::size_t first = 0; first < n; ++first) {
    if (!begins(first) || !std::isfinite(at[first].range)) {continue;}
    std::size_t count = 1;
    while (count < n && !begins(first + count)) {++count;}
    const auto & a = at[first], & b = at[(first + count - 1) % n];
    double extent = 0.0;  // not from end to end: what reaches round the robot has them side by side
    for (std::size_t i = first; i < first + count; ++i) {
      extent = std::max(extent, std::hypot(at[i % n].x - a.x, at[i % n].y - a.y));
    }
    if (count < LEAST || extent > wide ||
      at[(first + n - 1) % n].range < a.range || at[(first + count) % n].range < b.range)
    {
      continue;
    }
    for (std::size_t i = first; i < first + count; ++i) {
      const auto & p = at[i % n];
      if (std::hypot(
          std::max(std::abs(p.x) - half_length, 0.0),
          std::max(std::abs(p.y) - half_width, 0.0)) <= reach)
      {
        return true;
      }
    }
  }
  return false;
}

}  // namespace rover_navigation
