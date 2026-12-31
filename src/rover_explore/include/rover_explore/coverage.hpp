// Which wall faces the camera has had a readable view of. ROS-free.
//
// Signs are flat: seeing the floor in front of a surface, or the surface at a grazing angle, teaches
// nothing about what is printed on it. So coverage is kept per face of an occupied cell, and a face
// counts only when seen from a reading distance and angle. A blade sign sticks out of its wall and
// may be too thin to survive in the map: a wall seen dead ahead shows such a sign edge-on, so a
// wall face also has to be seen from somewhat to the side (min_incidence) to count.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "rover_explore/grid.hpp"

namespace rover_explore
{

struct CameraModel
{
  double fov{1.396};  ///< Horizontal field of view, radians.
  double range{3.0};  ///< Distance up to which a sign can be read, metres.
  double max_incidence{1.05};  ///< Largest angle off the surface normal that can still be read.
  double min_incidence{0.0};   ///< Views closer to the normal than this do not count.
};

/// One side of an occupied cell that borders on free space.
struct Face
{
  Point centre;  ///< Of the occupied cell.
  Cell normal;   ///< Unit step from the cell into the free space.
};

/// Set of coarse world faces read by the camera. Anchored to the world, so the map may grow.
class Coverage
{
public:
  /// `drift`: how far a surface may move, as SLAM corrects the map, and still count as the same.
  explicit Coverage(double resolution = 0.2, double drift = 0.1)
  : resolution_(resolution), drift_(drift) {}

  using Key = std::uint64_t;

  [[nodiscard]] Key key(const Face & face) const
  {
    const auto x = static_cast<std::uint32_t>(
      static_cast<int>(std::floor(face.centre.x / resolution_))) & 0x7fffffffU;
    const auto y = static_cast<std::uint32_t>(
      static_cast<int>(std::floor(face.centre.y / resolution_))) & 0x7fffffffU;
    const auto side = static_cast<Key>(
      face.normal.x != 0 ? (face.normal.x > 0 ? 0 : 1) : (face.normal.y > 0 ? 2 : 3));
    return (static_cast<Key>(x) << 33U) | (static_cast<Key>(y) << 2U) | side;
  }
  [[nodiscard]] double resolution() const {return resolution_;}
  [[nodiscard]] bool seen(const Face & face) const
  {
    const int steps = static_cast<int>(std::ceil(drift_ / resolution_ - 1e-9));
    for (int i = -steps; i <= steps; ++i) {
      const double shift = steps == 0 ? 0.0 : drift_ * i / steps;
      const Point p{face.centre.x + shift * face.normal.x, face.centre.y + shift * face.normal.y};
      if (known(key({p, face.normal}))) {return true;}
    }
    return false;
  }
  /// Width of the unread stretch of surface that `face` is part of, measured up to `limit`.
  [[nodiscard]] double unread_width(const Grid & map, const Face & face, double limit) const;
  [[nodiscard]] std::size_t size() const {return seen_.size();}
  /// The faces another robot has read, in place of what it had told before.
  void hear(const std::string & robot, const std::vector<Face> & faces)
  {
    auto & keys = heard_[robot];
    keys.clear();
    for (const Face & face : faces) {keys.insert(key(face));}
  }
  /// What this robot has read itself, where it was last seen.
  [[nodiscard]] std::vector<Face> faces() const
  {
    std::vector<Face> all;
    all.reserve(seen_.size());
    for (const auto & [key, face] : seen_) {all.push_back(face);}
    return all;
  }
  void clear() {seen_.clear(); heard_.clear();}

  /// Marks the faces inside the camera's field of view that can be read from there.
  void observe(const Grid & map, Pose2 camera, const CameraModel & model);

private:
  [[nodiscard]] bool known(Key key) const
  {
    return seen_.count(key) != 0 || std::any_of(
      heard_.begin(), heard_.end(), [&](const auto & robot) {return robot.second.count(key) != 0;});
  }

  double resolution_;
  double drift_;
  std::unordered_map<Key, Face> seen_;
  std::unordered_map<std::string, std::unordered_set<Key>> heard_;
};

/// Calls `visit(face, bearing)` for every readable face hit by rays fanned over `sweep` radians.
template<typename Visit>
void cast_rays(
  const Grid & map, Point from, double first_bearing, double sweep, const CameraModel & model,
  double spacing, Visit && visit)
{
  const int rays = std::max(1, static_cast<int>(std::ceil(sweep * model.range / spacing)));
  const double step = map.resolution();  // finer than the walls, or rays slip through
  const double facing = std::cos(model.max_incidence);
  const double head_on = std::cos(model.min_incidence);
  for (int i = 0; i <= rays; ++i) {
    const double bearing = first_bearing + sweep * i / rays;
    const double dx = std::cos(bearing);
    const double dy = std::sin(bearing);
    Cell before = map.cell(from);
    for (double r = 0.0; r <= model.range; r += step) {
      const Cell cell = map.cell({from.x + r * dx, from.y + r * dy});
      if (map.free(cell)) {
        before = cell;
        continue;
      }
      if (map.at(cell) < Grid::kOccupied) {break;}  // unknown: nothing to read there yet
      // A lone cell is noise, not a surface.
      bool lone = true;
      for (int ny = -1; ny <= 1; ++ny) {
        for (int nx = -1; nx <= 1; ++nx) {
          if ((nx != 0 || ny != 0) && map.at(Cell{cell.x + nx, cell.y + ny}) >= Grid::kOccupied) {
            lone = false;
          }
        }
      }
      if (lone) {break;}
      for (const Cell normal : {Cell{before.x - cell.x, 0}, Cell{0, before.y - cell.y}}) {
        if ((normal.x == 0 && normal.y == 0) || std::abs(normal.x) > 1 || std::abs(normal.y) > 1) {
          continue;
        }
        const double towards = -(dx * normal.x + dy * normal.y);
        if (towards >= facing && towards <= head_on + 1e-9 &&
          map.free(Cell{cell.x + normal.x, cell.y + normal.y}))
        {
          visit(Face{map.centre(cell), normal}, bearing);
        }
      }
      break;
    }
  }
}

}  // namespace rover_explore
