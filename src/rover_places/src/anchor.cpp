#include "rover_places/anchor.hpp"

#include <algorithm>
#include <cmath>

namespace rover_places
{

Point Rigid2::rotate(Point p) const
{
  return {std::cos(theta) * p.x - std::sin(theta) * p.y,
    std::sin(theta) * p.x + std::cos(theta) * p.y};
}

Point Rigid2::apply(Point p) const
{
  const Point r = rotate(p);
  return {r.x + shift.x, r.y + shift.y};
}

Pose2 Rigid2::apply(Pose2 p) const
{
  const Point moved = apply(p.point());
  return {moved.x, moved.y, rover_explore::wrap(p.yaw + theta)};
}

void Anchor::attach(const PoseGraph & graph, Point at, std::size_t count, double radius)
{
  nodes_.clear();
  for (const auto & [id, position] : graph) {
    if (rover_explore::distance(position, at) <= radius) {nodes_.emplace_back(id, position);}
  }
  const auto keep = std::min(count, nodes_.size());
  std::partial_sort(
    nodes_.begin(), nodes_.begin() + static_cast<std::ptrdiff_t>(keep), nodes_.end(),
    [&](const auto & a, const auto & b) {
      return rover_explore::distance(a.second, at) < rover_explore::distance(b.second, at);
    });
  nodes_.resize(keep);
}

Rigid2 Anchor::correction(const PoseGraph & graph) const
{
  std::vector<std::pair<Point, Point>> pairs;  // then, now
  for (const auto & [id, then] : nodes_) {
    if (const auto now = graph.find(id); now != graph.end()) {
      pairs.emplace_back(then, now->second);
    }
  }
  if (pairs.empty()) {return {};}

  Point from;
  Point to;
  for (const auto & [a, b] : pairs) {
    from.x += a.x / static_cast<double>(pairs.size());
    from.y += a.y / static_cast<double>(pairs.size());
    to.x += b.x / static_cast<double>(pairs.size());
    to.y += b.y / static_cast<double>(pairs.size());
  }
  double dot = 0.0;
  double cross = 0.0;
  double spread = 0.0;
  for (const auto & [a, b] : pairs) {
    const Point p{a.x - from.x, a.y - from.y};
    const Point q{b.x - to.x, b.y - to.y};
    dot += p.x * q.x + p.y * q.y;
    cross += p.x * q.y - p.y * q.x;
    spread = std::max(spread, std::hypot(p.x, p.y));
  }
  // Nodes on top of each other say nothing about rotation.
  Rigid2 result{spread > 0.2 ? std::atan2(cross, dot) : 0.0, {}};
  const Point rotated = result.rotate(from);
  result.shift = {to.x - rotated.x, to.y - rotated.y};
  return result;
}

}  // namespace rover_places
