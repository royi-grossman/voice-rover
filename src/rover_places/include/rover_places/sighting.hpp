// One view of a tag, and whether it is good enough to learn from. ROS-free.
#pragma once

#include <array>
#include <optional>

#include "rover_places/anchor.hpp"

namespace rover_places
{

using Vec3 = std::array<double, 3>;

struct SightingLimits
{
  double max_range{3.5};                 ///< Metres; pose noise grows with distance squared.
  double max_view_angle{1.05};           ///< Radians off the tag normal (grazing views).
  double max_normal_tilt{0.35};          ///< |z| of the normal: signs are vertical, so a
                                         ///< tilted estimate is the other PnP solution.
};

struct Sighting
{
  double stamp{0.0};
  Point tag{};                           ///< Tag centre in the map plane.
  Point normal{1.0, 0.0};                ///< Unit vector out of the sign's visible face.
  Pose2 camera{};                        ///< Where it was seen from.
  double weight{1.0};
  Anchor anchor{};
};

/// `tag_axis` is the tag frame's z axis in the map; its sign does not matter.
[[nodiscard]] std::optional<Sighting> evaluate_sighting(
  double stamp, const Vec3 & tag, const Vec3 & tag_axis, const Vec3 & camera,
  const SightingLimits & limits);

}  // namespace rover_places
