#include "rover_places/standing.hpp"

#include <array>
#include <cmath>
#include <limits>

namespace rover_places
{
namespace
{

constexpr double kAhead = 0.2;  // rad off the axis of the sign: still straight ahead of it
constexpr double kFurther = 1.15;  // times the usual distance: worth coming nearer
constexpr double kSquare = 0.7;  // m, from the middle of the painted square to its corners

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
  const rover_explore::Grid & map, Point tag, Point normal, const StandingParams & params,
  const std::optional<Pose2> & current)
{
  // Candidates in order of preference: off-axis angle first, then distance.
  constexpr std::array<double, 7> kAngles{0.0, 0.26, -0.26, 0.52, -0.52, 0.79, -0.79};
  constexpr std::array<double, 5> kScales{1.0, 0.85, 1.25, 1.5, 0.75};
  const double axis = std::atan2(normal.y, normal.x);
  const Point pile{
    tag.x + params.pile_ahead * std::cos(axis), tag.y + params.pile_ahead * std::sin(axis)};
  const auto beside_pile = [&](Point p, double margin) {
      return rover_explore::distance(p, pile) >= params.pile_room - margin;
    };
  const auto usable = [&](Point p, double clearance) {
      if (!clear_disc(map, p, clearance)) {return false;}
      // High piles are on the map. The sign hangs above them, so only the way to the square counts.
      Point end = tag;
      double margin = 0.2;  // the sign itself is an obstacle in the map
      const double far = rover_explore::distance(p, tag);
      if (params.pile_room > kSquare && rover_explore::distance(p, pile) > kSquare) {
        for (double on = 0.0; on < far; on += map.resolution()) {
          end = {p.x + on / far * (tag.x - p.x), p.y + on / far * (tag.y - p.y)};
          if (rover_explore::distance(end, pile) <= kSquare) {break;}
        }
        margin = 0.0;
      }
      return rover_explore::line_of_sight(map, p, end, margin);
    };
  const auto facing = [&](Point p) {
      return Pose2{p.x, p.y, std::atan2(tag.y - p.y, tag.x - p.x)};
    };
  // Before a square it stops where the piles leave room, before other signs near by.
  const double usual =
    params.pile_room > 0.0 ? params.pile_ahead + params.pile_room : params.distance;
  // The best candidate that is less than `limit` off the axis.
  const auto best = [&](double limit, bool pile_free) -> std::optional<Pose2> {
      const double distance = pile_free ? usual : params.distance;
      for (const double angle : kAngles) {
        if (std::abs(angle) >= limit) {break;}
        for (const double scale : kScales) {
          const double range = distance * scale;
          const Point p{
            tag.x + range * std::cos(axis + angle), tag.y + range * std::sin(axis + angle)};
          if (pile_free && !beside_pile(p, 1e-6)) {continue;}  // the usual distance is just enough
          if (usable(p, params.clearance)) {return facing(p);}
        }
      }
      return std::nullopt;
    };
  if (current) {
    // Just outside the ranges of the candidates, as the estimate of the sign shifts a little.
    const Point p = current->point();
    const double scale = rover_explore::distance(p, tag) / usual;
    const double off = std::abs(
      rover_explore::wrap(std::atan2(p.y - tag.y, p.x - tag.x) - axis));
    if (scale > 0.65 && scale < 1.6 && off < 0.9 &&
      usable(p, params.clearance - map.resolution()))
    {
      if (!beside_pile(p, map.resolution())) {
        return best(std::numeric_limits<double>::infinity(), true).value_or(facing(p));
      }
      // A sign is often first read in passing, while the floor in front of it is not on the map yet.
      // A pose far to the side must not stay once there is room straight ahead. Before a square
      // not even one a little to the side: from there the way round the piles is long.
      const double nearer = params.pile_room > 0.0 ? kAhead : 0.6;
      // The same goes for one straight ahead, but further back than usual.
      const Point ahead{tag.x + usual * std::cos(axis), tag.y + usual * std::sin(axis)};
      if (scale > kFurther && off < kAhead && usable(ahead, params.clearance)) {
        return facing(ahead);
      }
      return best(off - nearer, true).value_or(facing(p));
    }
  }
  const auto free = best(std::numeric_limits<double>::infinity(), true);
  return free ? free : best(std::numeric_limits<double>::infinity(), false);
}

Pose2 dock_pose(Point tag, Point normal, Point open, const DockParams & params)
{
  const Point left{-normal.y, normal.x};
  const double lean = (open.x - tag.x) * left.x + (open.y - tag.y) * left.y;
  const double side = lean < 0.0 ? -params.side : params.side;
  return {
    tag.x + params.distance * normal.x + side * left.x,
    tag.y + params.distance * normal.y + side * left.y,
    std::atan2(-normal.y, -normal.x)};
}

}  // namespace rover_places
