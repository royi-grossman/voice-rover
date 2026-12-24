// Ties a map position to SLAM pose-graph nodes, so that it follows loop closures. ROS-free.
#pragma once

#include <unordered_map>
#include <utility>
#include <vector>

#include "rover_explore/grid.hpp"

namespace rover_places
{

using rover_explore::Point;
using rover_explore::Pose2;

/// Current positions of the SLAM graph nodes, by node id.
using PoseGraph = std::unordered_map<int, Point>;

/// Rotation about the origin followed by a translation.
struct Rigid2
{
  double theta{0.0};
  Point shift{};

  [[nodiscard]] Point rotate(Point p) const;
  [[nodiscard]] Point apply(Point p) const;
  [[nodiscard]] Pose2 apply(Pose2 p) const;
};

/// The nodes nearest to a point, with where they were when the point was measured.
class Anchor
{
public:
  [[nodiscard]] bool empty() const {return nodes_.empty();}
  void attach(const PoseGraph & graph, Point at, std::size_t count = 6, double radius = 4.0);
  /// Least-squares motion of the anchoring nodes since attach(); identity if none survive.
  [[nodiscard]] Rigid2 correction(const PoseGraph & graph) const;

private:
  std::vector<std::pair<int, Point>> nodes_;
};

}  // namespace rover_places
