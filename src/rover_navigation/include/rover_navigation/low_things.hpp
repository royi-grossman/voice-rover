// Remembers what lies lower than the lidar looks. ROS-free.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace rover_navigation
{

struct LowThingsParams
{
  double resolution{0.05};   ///< Size of a remembered cell, metres.
  double min_height{0.04};   ///< Above the floor; lower points are the floor itself.
  double max_height{0.23};   ///< Just below the lidar, which sees whatever is higher.
  double floor{0.02};        ///< Up to here a point shows that the floor is free.
  double lidar_reach{0.2};   ///< This close to a lidar point a cell is left to the lidar.
  int sightings{3};          ///< Seen in so many pictures ...
  double min_time{0.5};      ///< ... over so many seconds, it is no passer-by.
  double range{4.0};         ///< Forgotten when the robot is further away, metres.
  double unseen{0.4};        ///< So far beside a thing, floor nobody has seen belongs to it, metres.
  double robot{0.25};        ///< Where the robot stands there is floor, this far around its centre.
};

struct Point3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

/// The camera's rows meet the floor further and further apart, 0.15 m at the end of its range. Adds
/// floor points between neighbouring rows of a picture, unless something is seen in between.
/// `picture` is row after row, `width` points each; what the camera did not measure is NaN.
[[nodiscard]] inline std::vector<Point3> floor_between_rows(
  const std::vector<Point3> & picture, std::size_t width, const LowThingsParams & params)
{
  std::vector<Point3> floor;
  for (std::size_t i = width; i < picture.size(); ++i) {
    const Point3 & a = picture[i - width];
    const Point3 & b = picture[i];
    if (!(std::abs(a.z) <= params.floor && std::abs(b.z) <= params.floor)) {continue;}
    const double gap = std::hypot(a.x - b.x, a.y - b.y);
    if (gap > 0.25) {continue;}
    const int steps = static_cast<int>(gap / (0.5 * params.resolution));
    for (int s = 1; s <= steps; ++s) {
      const double t = static_cast<double>(s) / (steps + 1);
      floor.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), 0.0});
    }
  }
  return floor;
}

/// Pallets, forks and cartons on the floor are seen by the depth camera only, and not once the robot
/// stands beside them. A costmap forgets them there: it frees what the robot's padded footprint
/// covers, and recoveries clear it as a whole. This keeps them, in a frame fixed to the floor.
///
/// Often the camera sees only one end of a thing, and the robot reaches the other one in a curve with
/// that end just outside the picture. So floor beside a thing counts as part of it until it is seen.
class LowThings
{
public:
  explicit LowThings(LowThingsParams params = {})
  : params_(params) {}

  /// One picture: camera and lidar points in the fixed frame, heights above the floor.
  void update(
    double time, const std::vector<Point3> & camera, const std::vector<Point3> & lidar,
    double robot_x, double robot_y)
  {
    Cells low;
    Cells free;
    for (const Point3 & p : camera) {
      if (p.z >= params_.min_height && p.z <= params_.max_height) {
        low.insert(key(p.x, p.y));
      } else if (std::abs(p.z) <= params_.floor) {
        free.insert(key(p.x, p.y));
      }
    }
    for (const Key k : free) {
      if (low.count(k) == 0) {
        things_.erase(k);
        floor_.insert(k);
      }
    }
    around(key(robot_x, robot_y), params_.robot, [this](Key k) {floor_.insert(k);});

    Cells high;
    for (const Point3 & p : lidar) {high.insert(key(p.x, p.y));}
    // From a moving robot the few rows that reach a thing far away meet other cells each time, so a
    // sighting counts for the neighbouring cells as well.
    Cells touched;
    for (auto k = low.begin(); k != low.end(); ) {
      floor_.erase(*k);
      if (near(*k, high)) {
        k = low.erase(k);
        continue;
      }
      around(*k, 1.5 * params_.resolution, [&touched](Key beside) {touched.insert(beside);});
      ++k;
    }
    for (const Key k : touched) {
      Thing & thing = things_.try_emplace(k, Thing{time}).first->second;
      ++thing.sightings;
      thing.hit = thing.hit || low.count(k) != 0;
      thing.kept = thing.kept || (thing.hit && thing.sightings >= params_.sightings &&
        time - thing.first >= params_.min_time);
    }

    const auto far = [&](Key k) {
        const Point3 p = centre(k);
        return std::hypot(p.x - robot_x, p.y - robot_y) > params_.range;
      };
    for (auto it = things_.begin(); it != things_.end(); ) {
      // Passers-by leave cells behind that were never confirmed.
      const bool stale = !it->second.kept && time - it->second.first > 10.0;
      it = stale || far(it->first) ? things_.erase(it) : std::next(it);
    }
    for (auto it = floor_.begin(); it != floor_.end(); ) {
      it = far(*it) ? floor_.erase(it) : std::next(it);
    }
  }

  /// Centres of the remembered cells and of the unseen floor beside them, on the floor.
  [[nodiscard]] std::vector<Point3> points() const
  {
    std::vector<std::pair<Key, Key>> found;  // a cell and the seen one it belongs to
    Cells known;
    for (const auto & [k, thing] : things_) {
      if (thing.kept) {
        found.emplace_back(k, k);
        known.insert(k);
      }
    }
    for (std::size_t i = 0; i < found.size(); ++i) {
      const auto [cell, source] = found[i];
      const auto [x, y] = split(cell);
      const Point3 from = centre(source);
      for (const Key next : {join(x + 1, y), join(x - 1, y), join(x, y + 1), join(x, y - 1)}) {
        const Point3 p = centre(next);
        if (floor_.count(next) == 0 && std::hypot(p.x - from.x, p.y - from.y) <= params_.unseen &&
          known.insert(next).second)
        {
          found.emplace_back(next, source);
        }
      }
    }
    std::vector<Point3> result;
    result.reserve(found.size());
    for (const auto & cell : found) {result.push_back(centre(cell.first));}
    return result;
  }

private:
  using Key = std::int64_t;
  using Cells = std::unordered_set<Key>;
  struct Thing
  {
    double first{0.0};
    int sightings{0};  ///< Pictures with something low here or in a neighbouring cell.
    bool hit{false};   ///< Something low was here, not only beside it.
    bool kept{false};
  };

  static Key join(std::int64_t x, std::int64_t y) {return x * (Key{1} << 32) + y;}
  static std::pair<std::int64_t, std::int64_t> split(Key k)
  {
    const auto y = static_cast<std::int64_t>(static_cast<std::int32_t>(k & 0xffffffff));
    return {(k - y) / (Key{1} << 32), y};
  }
  [[nodiscard]] Key key(double x, double y) const
  {
    return join(
      static_cast<std::int64_t>(std::floor(x / params_.resolution)),
      static_cast<std::int64_t>(std::floor(y / params_.resolution)));
  }
  [[nodiscard]] Point3 centre(Key k) const
  {
    const auto [x, y] = split(k);
    return {(static_cast<double>(x) + 0.5) * params_.resolution,
      (static_cast<double>(y) + 0.5) * params_.resolution, 0.0};
  }
  template<typename Visit>
  void around(Key k, double radius, Visit && visit) const
  {
    const auto [x, y] = split(k);
    const double cells = radius / params_.resolution;
    const auto reach = static_cast<std::int64_t>(std::floor(cells));
    for (std::int64_t dy = -reach; dy <= reach; ++dy) {
      for (std::int64_t dx = -reach; dx <= reach; ++dx) {
        if (static_cast<double>(dx * dx + dy * dy) <= cells * cells + 1e-6) {
          visit(join(x + dx, y + dy));
        }
      }
    }
  }
  [[nodiscard]] bool near(Key k, const Cells & high) const
  {
    bool found = false;
    around(k, params_.lidar_reach, [&](Key beside) {found = found || high.count(beside) != 0;});
    return found;
  }

  LowThingsParams params_;
  std::unordered_map<Key, Thing> things_;
  Cells floor_;  ///< Seen to be free.
};

}  // namespace rover_navigation
