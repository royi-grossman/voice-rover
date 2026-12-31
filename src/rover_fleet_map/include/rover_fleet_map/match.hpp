// How one scan lies on what others have seen: every point is drawn to the wall next to it. ROS-free.
#pragma once

#include <array>
#include <optional>
#include <vector>

#include "rover_explore/grid.hpp"

namespace rover_fleet_map
{

/// A point on a surface, and which way the surface faces.
struct Wall
{
  rover_explore::Point at;
  rover_explore::Point facing;
};

/// The surfaces in a cloud of points, one for each 5 cm. What is no surface is left out.
[[nodiscard]] std::vector<Wall> walls(const std::vector<rover_explore::Point> & cloud);

struct Match
{
  rover_explore::Pose2 pose;  ///< Where the scan was taken, corrected.
  double share{0.0};          ///< Of its points that lie on a wall then.
  /// Of x, y and yaw, row by row. Along a bare corridor the place stays open, and this says so.
  std::array<double, 9> covariance{};
};

/// `seen` in the frame of the walls, as taken from `pose`. Nothing if hardly a point has a wall
/// near it. Finds shifts up to `reach` (m).
[[nodiscard]] std::optional<Match> match(
  const std::vector<Wall> & walls, const std::vector<rover_explore::Point> & seen,
  const rover_explore::Pose2 & pose, double reach = 0.4);

}  // namespace rover_fleet_map
