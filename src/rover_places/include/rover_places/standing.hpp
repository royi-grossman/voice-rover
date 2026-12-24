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
};

/// The free pose closest to straight in front of the sign, facing it.
[[nodiscard]] std::optional<Pose2> standing_pose(
  const rover_explore::Grid & map, Point tag, Point normal, const StandingParams & params = {});

}  // namespace rover_places
