#include "rover_explore/frontier.hpp"

#include <algorithm>
#include <array>
#include <functional>
#include <limits>
#include <queue>
#include <utility>

namespace rover_explore
{
namespace
{

constexpr std::array<Cell, 8> kNeighbours{{
  {1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}}};
/// Costmap value of a cell where the robot's footprint would hit something.
constexpr int8_t kInscribed = 99;
/// Longer boundaries are cut up: one target, once given up, would otherwise write off all of it.
constexpr double kMaxSpan = 4.0;

bool is_frontier(const Grid & map, Cell c)
{
  if (!map.free(c)) {return false;}
  return std::any_of(
    kNeighbours.begin(), kNeighbours.begin() + 4, [&](Cell d) {
      const Cell n{c.x + d.x, c.y + d.y};
      return map.contains(n) && map.at(n) == Grid::kUnknown;
    });
}

Frontier summarise(const Grid & map, const std::vector<Cell> & members)
{
  Frontier frontier;
  Point sum;
  Point outward;
  for (const Cell c : members) {
    const Point p = map.centre(c);
    frontier.cells.push_back(p);
    sum.x += p.x;
    sum.y += p.y;
    for (const Cell d : kNeighbours) {
      if (map.at(Cell{c.x + d.x, c.y + d.y}) == Grid::kUnknown) {
        outward.x += d.x;
        outward.y += d.y;
      }
    }
  }
  const auto n = static_cast<double>(members.size());
  const Point centroid{sum.x / n, sum.y / n};
  frontier.target = *std::min_element(
    frontier.cells.begin(), frontier.cells.end(),
    [&](Point a, Point b) {return distance(a, centroid) < distance(b, centroid);});
  frontier.length = n * map.resolution();
  frontier.heading = std::atan2(outward.y, outward.x);
  return frontier;
}

/// Halves `members` across their longer side until each part fits, and keeps the long enough ones.
void add(
  const Grid & map, const std::vector<Cell> & members, double min_length,
  std::vector<Frontier> & frontiers)
{
  if (static_cast<double>(members.size()) * map.resolution() < min_length) {return;}
  const auto [left, right] = std::minmax_element(
    members.begin(), members.end(), [](Cell a, Cell b) {return a.x < b.x;});
  const auto [bottom, top] = std::minmax_element(
    members.begin(), members.end(), [](Cell a, Cell b) {return a.y < b.y;});
  const int width = right->x - left->x;
  const int height = top->y - bottom->y;
  if (std::max(width, height) * map.resolution() <= kMaxSpan) {
    frontiers.push_back(summarise(map, members));
    return;
  }
  const bool across = width >= height;
  const int middle = across ? left->x + width / 2 : bottom->y + height / 2;
  std::vector<Cell> first;
  std::vector<Cell> second;
  for (const Cell c : members) {
    ((across ? c.x : c.y) <= middle ? first : second).push_back(c);
  }
  add(map, first, min_length, frontiers);
  add(map, second, min_length, frontiers);
}

}  // namespace

std::vector<Frontier> find_frontiers(const Grid & map, double min_length)
{
  std::vector<Frontier> frontiers;
  std::vector<bool> visited(map.size(), false);
  std::vector<Cell> members;
  for (std::size_t i = 0; i < map.size(); ++i) {
    if (visited[i] || !is_frontier(map, map.cell(i))) {continue;}
    visited[i] = true;
    members.assign(1, map.cell(i));
    for (std::size_t head = 0; head < members.size(); ++head) {
      const Cell c = members[head];
      for (const Cell d : kNeighbours) {
        const Cell n{c.x + d.x, c.y + d.y};
        if (map.contains(n) && !visited[map.index(n)] && is_frontier(map, n)) {
          visited[map.index(n)] = true;
          members.push_back(n);
        }
      }
    }
    add(map, members, min_length, frontiers);
  }
  return frontiers;
}

bool fits(const Grid & costmap, Point point) {return costmap.at(point) < kInscribed;}

Reachability::Reachability(const Grid & map, const Grid * costmap, Point start)
: map_(map), distance_(map.size(), std::numeric_limits<float>::infinity())
{
  const auto drivable = [&](Cell c) {
      return map.free(c) && (costmap == nullptr || fits(*costmap, map.centre(c)));
    };
  using Entry = std::pair<float, std::size_t>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<>> queue;

  // The robot may stand on a cell that is not drivable (noise, inflation): begin nearby.
  const Cell origin = map.cell(start);
  const int reach = static_cast<int>(std::ceil(0.4 / map.resolution()));
  for (int ring = 0; ring <= reach && queue.empty(); ++ring) {
    for (int y = -ring; y <= ring; ++y) {
      for (int x = -ring; x <= ring; ++x) {
        const Cell c{origin.x + x, origin.y + y};
        if (std::max(std::abs(x), std::abs(y)) != ring || !drivable(c)) {continue;}
        distance_[map.index(c)] = static_cast<float>(distance(map.centre(c), start));
        queue.emplace(distance_[map.index(c)], map.index(c));
      }
    }
  }

  stuck_ = queue.empty();

  const auto straight = static_cast<float>(map.resolution());
  const auto diagonal = straight * static_cast<float>(M_SQRT2);
  while (!queue.empty()) {
    const auto [travelled, index] = queue.top();
    queue.pop();
    if (travelled > distance_[index]) {continue;}
    const Cell c = map.cell(index);
    for (const Cell d : kNeighbours) {
      const Cell n{c.x + d.x, c.y + d.y};
      if (!map.contains(n) || !drivable(n)) {continue;}
      const float next = travelled + (d.x != 0 && d.y != 0 ? diagonal : straight);
      if (next < distance_[map.index(n)]) {
        distance_[map.index(n)] = next;
        queue.emplace(next, map.index(n));
      }
    }
  }
}

std::optional<double> Reachability::distance_to(Cell cell) const
{
  if (!map_.contains(cell) || std::isinf(distance_[map_.index(cell)])) {return std::nullopt;}
  return distance_[map_.index(cell)];
}

std::vector<Cell> Reachability::path_to(Cell cell) const
{
  std::vector<Cell> path;
  if (!distance_to(cell)) {return path;}
  path.push_back(cell);
  for (bool closer = true; closer; ) {
    closer = false;
    Cell next = path.back();
    for (const Cell d : kNeighbours) {
      const Cell n{path.back().x + d.x, path.back().y + d.y};
      const auto travel = distance_to(n);
      if (travel && *travel < *distance_to(next)) {
        next = n;
        closer = true;
      }
    }
    if (closer) {path.push_back(next);}
  }
  std::reverse(path.begin(), path.end());
  return path;
}

std::optional<Cell> Reachability::nearest(Point point, double radius) const
{
  const Cell centre = map_.cell(point);
  const int reach = static_cast<int>(std::ceil(radius / map_.resolution()));
  std::optional<Cell> best;
  double best_distance = radius;
  for (int y = centre.y - reach; y <= centre.y + reach; ++y) {
    for (int x = centre.x - reach; x <= centre.x + reach; ++x) {
      const Cell c{x, y};
      const double d = distance(map_.centre(c), point);
      if (d <= best_distance && distance_to(c)) {
        best = c;
        best_distance = d;
      }
    }
  }
  return best;
}

}  // namespace rover_explore
