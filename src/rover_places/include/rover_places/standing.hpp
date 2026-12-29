// Where the robot should stand to "be at" a sign. ROS-free.
#pragma once

#include <optional>

#include "rover_explore/grid.hpp"
#include "rover_places/anchor.hpp"

namespace rover_places
{

struct StandingParams
{
  double distance{0.8};   ///< Preferred distance from the sign, metres.
  double clearance{0.3};  ///< Radius around the robot's centre that must be known free.
  /// Where boxes are piled up, straight in front of the sign, and how far the robot's centre keeps
  /// from there if it can. A low pile is not on the map. 0: nothing is put down at this sign.
  double pile_ahead{0.0};
  double pile_room{0.0};
};

/// The free pose closest to straight in front of the sign, facing it. `current` is kept for as long
/// as it is a possible answer: single map cells flicker, and a goal that jumps sideways when the
/// robot is about to arrive leaves it beside the goal, where a differential drive gets stuck.
[[nodiscard]] std::optional<Pose2> standing_pose(
  const rover_explore::Grid & map, Point tag, Point normal, const StandingParams & params = {},
  const std::optional<Pose2> & current = std::nullopt);

/// Where the charging plate lies, seen from the charging station's sign. The wall behind the sign's
/// blade is on one side of it, so the plate is off to the other.
struct DockParams
{
  double distance{0.9};  ///< Straight in front of the sign, metres.
  double side{0.35};     ///< From there towards the open side, metres.
};

/// The pose on the charging plate, parallel to the sign's normal and facing it. `open` is any point
/// on the open side: the standing pose, which needs free space around it, is one.
[[nodiscard]] Pose2 dock_pose(Point tag, Point normal, Point open, const DockParams & params = {});

}  // namespace rover_places
