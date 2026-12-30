#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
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

struct Point
{
  double x{0.0};
  double y{0.0};
};

/// Everything in a scan that is at most `wide` and in front of what the scan shows beside it, such as
/// a leg, in the frame that `mount` leads to. A table, a wall and a pile of boxes are wider. The scan
/// goes all the way round.
[[nodiscard]] inline std::vector<std::vector<Point>> narrow_things(
  const std::vector<float> & ranges, double angle_min, double angle_increment, double range_min,
  const Mount & mount, double wide)
{
  constexpr double GAP = 0.1;  // m between two readings that belong to different things
  constexpr std::size_t LEAST = 3;  // readings
  const std::size_t n = ranges.size();
  std::vector<double> range(n);
  std::vector<Point> at(n);
  for (std::size_t i = 0; i < n; ++i) {
    range[i] = std::isfinite(ranges[i]) && ranges[i] >= range_min ?
      ranges[i] : std::numeric_limits<double>::infinity();
    const double angle = mount.yaw + angle_min + static_cast<double>(i) * angle_increment;
    at[i] = {mount.x + range[i] * std::cos(angle), mount.y + range[i] * std::sin(angle)};
  }
  const auto apart = [](const Point & a, const Point & b) {
      return std::hypot(a.x - b.x, a.y - b.y);
    };
  const auto begins = [&](std::size_t i) {
      const std::size_t a = (i + n - 1) % n, b = i % n;
      return !std::isfinite(range[a]) || !std::isfinite(range[b]) || apart(at[a], at[b]) >= GAP;
    };
  std::vector<std::vector<Point>> things;
  for (std::size_t first = 0; first < n; ++first) {
    if (!begins(first) || !std::isfinite(range[first])) {continue;}
    std::vector<Point> thing{at[first]};
    double extent = 0.0;  // not from end to end: what reaches round the robot has them side by side
    while (thing.size() < n && !begins(first + thing.size())) {
      thing.push_back(at[(first + thing.size()) % n]);
      extent = std::max(extent, apart(thing.front(), thing.back()));
    }
    const std::size_t last = first + thing.size() - 1;
    if (thing.size() >= LEAST && extent <= wide && range[(first + n - 1) % n] >= range[first] &&
      range[(last + 1) % n] >= range[last % n])
    {
      things.push_back(std::move(thing));
    }
  }
  return things;
}

/// Whether something as narrow as a leg, or two legs side by side, stands within `reach` of the robot,
/// a rectangle around its origin.
[[nodiscard]] inline bool legs_near(
  const std::vector<float> & ranges, double angle_min, double angle_increment, double range_min,
  const Mount & mount, double half_length, double half_width, double reach, double wide = 0.35)
{
  for (const auto & thing :
    narrow_things(ranges, angle_min, angle_increment, range_min, mount, wide))
  {
    for (const auto & p : thing) {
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
