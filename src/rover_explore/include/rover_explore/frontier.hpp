// Frontier detection and reachability on an occupancy grid. ROS-free.
#pragma once

#include <optional>
#include <vector>

#include "rover_explore/grid.hpp"

namespace rover_explore
{

/// A connected boundary between known free and unknown space, or a part of a long one.
struct Frontier
{
  std::vector<Point> cells;
  Point target;       ///< Member cell closest to the centroid.
  double length{0.0};  ///< Approximate extent in metres.
  double heading{0.0};  ///< Direction from the boundary into the unknown.
};

/// Clusters (8-connected) of free cells that touch unknown space, at least `min_length` long, cut into parts no wider than 4 m.
[[nodiscard]] std::vector<Frontier> find_frontiers(const Grid & map, double min_length);

/// Whether the costmap has room for the robot's outline at a point. Outside it nothing is known.
[[nodiscard]] bool fits(const Grid & costmap, Point point);

/// Path distance from the robot to every cell it can drive to (Dijkstra, 8-connected).
class Reachability
{
public:
  /// A cell is drivable if the map says free and the costmap (if any) says no collision.
  Reachability(const Grid & map, const Grid * costmap, Point start);

  [[nodiscard]] std::optional<double> distance_to(Cell cell) const;
  /// The shortest way to a reachable cell, from the robot on.
  [[nodiscard]] std::vector<Cell> path_to(Cell cell) const;
  /// True when no drivable cell lies near the start: the robot is boxed in, not finished.
  [[nodiscard]] bool stuck() const {return stuck_;}
  /// The reachable cell closest to `point`, within `radius` metres of it.
  [[nodiscard]] std::optional<Cell> nearest(Point point, double radius) const;

private:
  const Grid & map_;
  std::vector<float> distance_;
  bool stuck_{false};
};

}  // namespace rover_explore
