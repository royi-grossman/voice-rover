// Remembers what lies lower than the lidar looks. ROS-free.
#pragma once

#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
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
};

struct Point3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

/// Pallets, forks and cartons on the floor are seen by the depth camera only, and not once the robot
/// stands beside them. A costmap forgets them there: it frees what the robot's padded footprint
/// covers, and recoveries clear it as a whole. This keeps them, in a frame fixed to the floor.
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
    std::unordered_set<Key> low;
    std::unordered_set<Key> free;
    for (const Point3 & p : camera) {
      if (p.z >= params_.min_height && p.z <= params_.max_height) {
        low.insert(key(p.x, p.y));
      } else if (std::abs(p.z) <= params_.floor) {
        free.insert(key(p.x, p.y));
      }
    }
    for (const Key k : free) {
      if (low.count(k) == 0) {things_.erase(k);}
    }
    std::unordered_set<Key> high;
    for (const Point3 & p : lidar) {high.insert(key(p.x, p.y));}
    for (const Key k : low) {
      if (near(k, high)) {continue;}
      const auto [thing, added] = things_.try_emplace(k, Thing{time, 0});
      ++thing->second.seen;
      thing->second.kept = thing->second.kept || (thing->second.seen >= params_.sightings &&
        time - thing->second.first >= params_.min_time);
    }
    for (auto it = things_.begin(); it != things_.end(); ) {
      const Point3 p = centre(it->first);
      // Passers-by leave cells behind that were never confirmed.
      const bool stale = !it->second.kept && time - it->second.first > 10.0;
      const bool far = std::hypot(p.x - robot_x, p.y - robot_y) > params_.range;
      it = stale || far ? things_.erase(it) : std::next(it);
    }
  }

  /// Centres of the remembered cells, on the floor.
  [[nodiscard]] std::vector<Point3> points() const
  {
    std::vector<Point3> result;
    for (const auto & [k, thing] : things_) {
      if (thing.kept) {result.push_back(centre(k));}
    }
    return result;
  }

private:
  using Key = std::int64_t;
  struct Thing
  {
    double first{0.0};
    int seen{0};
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
  [[nodiscard]] bool near(Key k, const std::unordered_set<Key> & high) const
  {
    const auto [x, y] = split(k);
    const auto reach = std::lround(params_.lidar_reach / params_.resolution);
    for (std::int64_t dy = -reach; dy <= reach; ++dy) {
      for (std::int64_t dx = -reach; dx <= reach; ++dx) {
        if (dx * dx + dy * dy <= reach * reach && high.count(join(x + dx, y + dy)) != 0) {
          return true;
        }
      }
    }
    return false;
  }

  LowThingsParams params_;
  std::unordered_map<Key, Thing> things_;
};

}  // namespace rover_navigation
