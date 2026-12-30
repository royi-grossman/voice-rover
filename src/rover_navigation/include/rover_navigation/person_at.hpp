#pragma once

#include <algorithm>
#include <cmath>

#include "rover_interfaces/msg/person_array.hpp"

namespace rover_navigation
{

/// Whether somebody stands within `radius` of a place, in the frame of `people`. Who was not seen
/// for longer than `forget` seconds may have left.
[[nodiscard]] inline bool person_at(
  const rover_interfaces::msg::PersonArray & people, double x, double y, double radius,
  double forget)
{
  return std::any_of(
    people.people.begin(), people.people.end(), [&](const auto & person) {
      const auto & at = person.pose.pose.position;
      return person.unseen <= forget && std::hypot(at.x - x, at.y - y) <= radius;
    });
}

}  // namespace rover_navigation
