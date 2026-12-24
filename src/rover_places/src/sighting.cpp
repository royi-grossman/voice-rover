#include "rover_places/sighting.hpp"

#include <algorithm>
#include <cmath>

namespace rover_places
{

std::optional<Sighting> evaluate_sighting(
  double stamp, const Vec3 & tag, const Vec3 & tag_axis, const Vec3 & camera,
  const SightingLimits & limits)
{
  const Vec3 ray{camera[0] - tag[0], camera[1] - tag[1], camera[2] - tag[2]};
  const double range = std::hypot(ray[0], ray[1], ray[2]);
  const double length = std::hypot(tag_axis[0], tag_axis[1], tag_axis[2]);
  if (!(range > 0.05 && range <= limits.max_range && length > 0.0)) {return std::nullopt;}

  double facing = (tag_axis[0] * ray[0] + tag_axis[1] * ray[1] + tag_axis[2] * ray[2]) /
    (range * length);
  // Only the face towards the camera can have been seen.
  const double sign = facing < 0.0 ? -1.0 : 1.0;
  facing *= sign;
  const Vec3 normal{sign * tag_axis[0] / length, sign * tag_axis[1] / length,
    sign * tag_axis[2] / length};
  const double view_angle = std::acos(std::clamp(facing, -1.0, 1.0));
  if (view_angle > limits.max_view_angle || std::abs(normal[2]) > limits.max_normal_tilt) {
    return std::nullopt;
  }

  const double flat = std::hypot(normal[0], normal[1]);
  Sighting s;
  s.stamp = stamp;
  s.tag = {tag[0], tag[1]};
  s.normal = {normal[0] / flat, normal[1] / flat};
  s.camera = {camera[0], camera[1], std::atan2(-ray[1], -ray[0])};
  s.weight = facing / std::pow(std::max(range, 0.5), 2);
  return s;
}

}  // namespace rover_places
