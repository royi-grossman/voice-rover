#include "rover_places/standing.hpp"

#include <array>
#include <cmath>

namespace rover_places
{
namespace
{

bool clear_disc(const rover_explore::Grid & map, Point centre, double radius)
{
  const auto middle = map.cell(centre);
  const int reach = static_cast<int>(std::ceil(radius / map.resolution()));
  for (int y = -reach; y <= reach; ++y) {
    for (int x = -reach; x <= reach; ++x) {
      const rover_explore::Cell c{middle.x + x, middle.y + y};
      if (rover_explore::distance(map.centre(c), centre) <= radius && !map.free(c)) {
        return false;
      }
    }
  }
  return true;
}

}  // namespace

std::optional<Pose2> standing_pose(
  const rover_explore::Grid & map, Point tag, Point normal, const StandingParams & params)
{
  // Candidates in order of preference: off-axis angle first, then distance.
  constexpr std::array<double, 7> kAngles{0.0, 0.26, -0.26, 0.52, -0.52, 0.79, -0.79};
  constexpr std::array<double, 5> kScales{1.0, 0.85, 1.25, 1.5, 0.75};
  const double axis = std::atan2(normal.y, normal.x);
  for (const double angle : kAngles) {
    for (const double scale : kScales) {
      const double range = params.distance * scale;
      const Point p{tag.x + range * std::cos(axis + angle), tag.y + range * std::sin(axis + angle)};
      // The sign itself is an obstacle in the map, hence the margin.
      if (clear_disc(map, p, params.clearance) && rover_explore::line_of_sight(map, p, tag, 0.2)) {
        return Pose2{p.x, p.y, std::atan2(tag.y - p.y, tag.x - p.x)};
      }
    }
  }
  return std::nullopt;
}

}  // namespace rover_places
