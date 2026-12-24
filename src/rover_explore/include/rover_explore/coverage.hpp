// What the forward-looking camera has seen of the free space. ROS-free.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <unordered_set>

#include "rover_explore/grid.hpp"

namespace rover_explore
{

struct CameraModel
{
  double fov{1.396};  ///< Horizontal field of view, radians.
  double range{3.0};  ///< Distance up to which a sign can be read, metres.
};

/// Set of coarse world cells seen by the camera. Anchored to the world, so the map may grow.
class Coverage
{
public:
  explicit Coverage(double resolution = 0.2)
  : resolution_(resolution) {}

  using Key = std::uint64_t;

  [[nodiscard]] Key key(Point p) const
  {
    const auto x = static_cast<std::uint32_t>(static_cast<int>(std::floor(p.x / resolution_)));
    const auto y = static_cast<std::uint32_t>(static_cast<int>(std::floor(p.y / resolution_)));
    return (static_cast<Key>(x) << 32U) | y;
  }
  [[nodiscard]] double resolution() const {return resolution_;}
  [[nodiscard]] bool seen(Point p) const {return seen_.count(key(p)) != 0;}
  [[nodiscard]] std::size_t size() const {return seen_.size();}
  void clear() {seen_.clear();}

  /// Marks the free space inside the camera's field of view that is not hidden by obstacles.
  void observe(const Grid & map, Pose2 camera, const CameraModel & model);

private:
  double resolution_;
  std::unordered_set<Key> seen_;
};

/// Calls `visit(point, bearing)` along rays fanned over `sweep` radians until they hit something.
template<typename Visit>
void cast_rays(
  const Grid & map, Point from, double first_bearing, double sweep, double range,
  double spacing, Visit && visit)
{
  const int rays = std::max(1, static_cast<int>(std::ceil(sweep * range / spacing)));
  const double step = map.resolution();  // finer than the walls, or rays slip through
  for (int i = 0; i <= rays; ++i) {
    const double bearing = first_bearing + sweep * i / rays;
    const double dx = std::cos(bearing);
    const double dy = std::sin(bearing);
    for (double r = 0.0; r <= range; r += step) {
      const Point p{from.x + r * dx, from.y + r * dy};
      if (!map.free(map.cell(p))) {break;}
      visit(p, bearing);
    }
  }
}

}  // namespace rover_explore
