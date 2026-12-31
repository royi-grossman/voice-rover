#include "rover_fleet_map/relation.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace rover_fleet_map
{
namespace
{

using rover_explore::distance;
using rover_explore::wrap;

/// For every cell, how far it is to the nearest obstacle, up to `reach`.
class Field
{
public:
  Field(const Grid & map, double reach)
  : map_(map), reach_(reach), distance_(map.size(), static_cast<float>(reach))
  {
    const int radius = static_cast<int>(std::ceil(reach / map.resolution()));
    for (std::size_t i = 0; i < map.size(); ++i) {
      const Cell c = map.cell(i);
      if (map.at(c) < Grid::kOccupied) {continue;}
      for (int y = -radius; y <= radius; ++y) {
        for (int x = -radius; x <= radius; ++x) {
          const Cell n{c.x + x, c.y + y};
          if (!map.contains(n)) {continue;}
          const auto d = static_cast<float>(std::hypot(x, y) * map.resolution());
          distance_[map.index(n)] = std::min(distance_[map.index(n)], d);
        }
      }
    }
  }

  /// Between the four cells around the point.
  [[nodiscard]] double at(Point p) const
  {
    const double half = map_.resolution() / 2.0;
    const Cell c = map_.cell(Point{p.x - half, p.y - half});
    if (!map_.contains(c) || !map_.contains(Cell{c.x + 1, c.y + 1})) {return reach_;}
    const Point corner = map_.centre(c);
    const double u = (p.x - corner.x) / map_.resolution();
    const double v = (p.y - corner.y) / map_.resolution();
    const auto value = [&](int x, int y) {
        return static_cast<double>(distance_[map_.index(Cell{c.x + x, c.y + y})]);
      };
    return (1 - u) * (1 - v) * value(0, 0) + u * (1 - v) * value(1, 0) +
           (1 - u) * v * value(0, 1) + u * v * value(1, 1);
  }

private:
  const Grid & map_;
  double reach_;
  std::vector<float> distance_;
};

/// A symmetric system of three equations.
struct Normal
{
  std::array<double, 9> a{};
  std::array<double, 3> b{};

  void add(const std::array<double, 3> & row, double residual, double weight)
  {
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t j = 0; j < 3; ++j) {a[3 * i + j] += weight * row[i] * row[j];}
      b[i] -= weight * row[i] * residual;
    }
  }

  [[nodiscard]] std::array<double, 3> solve() const
  {
    const auto determinant = [](const std::array<double, 9> & m) {
        return m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) +
               m[2] * (m[3] * m[7] - m[4] * m[6]);
      };
    const double whole = determinant(a);
    std::array<double, 3> x{};
    for (std::size_t column = 0; column < 3; ++column) {
      auto m = a;
      for (std::size_t row = 0; row < 3; ++row) {m[3 * row + column] = b[row];}
      x[column] = determinant(m) / whole;
    }
    return x;
  }
};

struct Pair
{
  Point first;
  Point second;
};

/// The motion that brings the signs of the second map onto those of the first. One sign does not say
/// how the maps are turned, nor do two close together.
Pose2 by_signs(const std::vector<Pair> & pairs, double yaw)
{
  Point a{};
  Point b{};
  for (const Pair & p : pairs) {
    a.x += p.first.x / pairs.size();
    a.y += p.first.y / pairs.size();
    b.x += p.second.x / pairs.size();
    b.y += p.second.y / pairs.size();
  }
  double dot = 0.0;
  double cross = 0.0;
  double spread = 0.0;
  for (const Pair & p : pairs) {
    const Point u{p.second.x - b.x, p.second.y - b.y};
    const Point v{p.first.x - a.x, p.first.y - a.y};
    dot += u.x * v.x + u.y * v.y;
    cross += u.x * v.y - u.y * v.x;
    spread = std::max(spread, std::hypot(u.x, u.y));
  }
  if (spread > 4.0) {yaw = std::atan2(cross, dot);}
  const Point turned = apply(Pose2{0.0, 0.0, yaw}, b);
  return {a.x - turned.x, a.y - turned.y, yaw};
}

/// Whether the signs lie on each other: most of them, as one may have been misread.
bool agree(const std::vector<Pair> & pairs, const Pose2 & shift, double limit)
{
  const auto good = std::count_if(
    pairs.begin(), pairs.end(),
    [&](const Pair & p) {return distance(p.first, apply(shift, p.second)) <= limit;});
  return 3 * static_cast<std::size_t>(good) >= 2 * pairs.size();
}

struct Fit
{
  Pose2 shift;
  double share{0.0};
  std::size_t cells{0};
};

Fit match(
  const Grid & first, const Field & field, const std::vector<Point> & obstacles,
  const std::vector<Pair> & signs, Pose2 start, const RelationParams & params)
{
  constexpr double kStep = 0.02;       // m, for the slope of the field
  constexpr double kStart = 0.3;       // m, how good the start is
  constexpr double kStartTurn = 0.03;  // rad
  constexpr double kSign = 0.1;        // m
  Fit fit{start};
  for (int round = 0; round < 30; ++round) {
    const double reach = round < 10 ? params.reach : params.reach / 2.0;
    Normal normal;
    // The start keeps what the walls do not say: along an aisle they fit everywhere.
    normal.add({1, 0, 0}, fit.shift.x - start.x, 1.0 / (kStart * kStart));
    normal.add({0, 1, 0}, fit.shift.y - start.y, 1.0 / (kStart * kStart));
    normal.add({0, 0, 1}, wrap(fit.shift.yaw - start.yaw), 1.0 / (kStartTurn * kStartTurn));
    const double c = std::cos(fit.shift.yaw);
    const double s = std::sin(fit.shift.yaw);
    for (const Pair & pair : signs) {
      const Point p = apply(fit.shift, pair.second);
      const double weight = 1.0 / (kSign * kSign);
      normal.add({1, 0, -s * pair.second.x - c * pair.second.y}, p.x - pair.first.x, weight);
      normal.add({0, 1, c * pair.second.x - s * pair.second.y}, p.y - pair.first.y, weight);
    }
    for (const Point & obstacle : obstacles) {
      const Point p = apply(fit.shift, obstacle);
      const double d = field.at(p);
      // Where the first one has not been, its walls only end: that draws the others to their ends.
      if (d >= reach || first.at(p) < 0) {continue;}
      const double dx = (field.at({p.x + kStep, p.y}) - field.at({p.x - kStep, p.y})) / (2 * kStep);
      const double dy = (field.at({p.x, p.y + kStep}) - field.at({p.x, p.y - kStep})) / (2 * kStep);
      const double turn =
        dx * (-s * obstacle.x - c * obstacle.y) + dy * (c * obstacle.x - s * obstacle.y);
      // Cells of one wall are wrong together: ten of them count as one.
      normal.add({dx, dy, turn}, d, 0.1 / (0.05 * 0.05));
    }
    const auto step = normal.solve();
    fit.shift.x += step[0];
    fit.shift.y += step[1];
    fit.shift.yaw = wrap(fit.shift.yaw + step[2]);
    if (round > 10 && std::hypot(step[0], step[1]) < 1e-4 && std::abs(step[2]) < 1e-5) {break;}
  }
  std::size_t good = 0;
  for (const Point & obstacle : obstacles) {
    const Point p = apply(fit.shift, obstacle);
    if (first.at(p) < 0) {continue;}  // the first one has not been there
    ++fit.cells;
    good += field.at(p) <= params.fit ? 1U : 0U;
  }
  fit.share = fit.cells ? static_cast<double>(good) / static_cast<double>(fit.cells) : 0.0;
  return fit;
}

}  // namespace

Point apply(const Pose2 & motion, Point point)
{
  const double c = std::cos(motion.yaw);
  const double s = std::sin(motion.yaw);
  return {motion.x + c * point.x - s * point.y, motion.y + s * point.x + c * point.y};
}

Pose2 apply(const Pose2 & motion, const Pose2 & pose)
{
  const Point p = apply(motion, pose.point());
  return {p.x, p.y, wrap(motion.yaw + pose.yaw)};
}

Pose2 inverse(const Pose2 & motion)
{
  const Point p = apply(Pose2{0.0, 0.0, -motion.yaw}, Point{-motion.x, -motion.y});
  return {p.x, p.y, -motion.yaw};
}

Relation relate(
  const Grid & first, const Signs & first_signs, const Grid & second, const Signs & second_signs,
  Pose2 now, Pose2 sure, const RelationParams & params)
{
  std::vector<Pair> pairs;
  for (const auto & [name, point] : second_signs) {
    if (const auto same = first_signs.find(name); same != first_signs.end()) {
      pairs.push_back({same->second, point});
    }
  }
  std::vector<Point> obstacles;
  for (std::size_t i = 0; i < second.size(); ++i) {
    if (second.at(second.cell(i)) >= Grid::kOccupied) {
      obstacles.push_back(second.centre(second.cell(i)));
    }
  }
  const Field field(first, params.reach);

  Relation result{now};
  result.signs = pairs.size();
  std::vector<Pose2> starts{now};
  if (!pairs.empty()) {starts.push_back(by_signs(pairs, now.yaw));}
  for (const Pose2 & start : starts) {
    const Fit fit = match(first, field, obstacles, {}, start, params);
    if (fit.cells < params.min_cells || fit.share < params.min_share) {continue;}
    const bool right = pairs.empty() ?
      distance(fit.shift.point(), sure.point()) <= params.max_drift &&
      std::abs(wrap(fit.shift.yaw - sure.yaw)) <= params.max_turn :
      agree(pairs, fit.shift, params.sign_limit);
    if (!right) {
      result.refused = true;
    } else if (!result.matched || fit.share > result.share) {
      // Once more, now that it is the right place, with the signs: they say how far along an aisle.
      const Fit both = match(first, field, obstacles, pairs, fit.shift, params);
      result.shift = both.shift;
      result.share = both.share;
      result.matched = true;
    }
  }
  // The walls do not say it, but the signs contradict what was believed.
  if (!result.matched && !pairs.empty() && !agree(pairs, now, params.sign_limit)) {
    const Pose2 shift = by_signs(pairs, now.yaw);
    if (agree(pairs, shift, params.sign_limit)) {result.shift = shift;}
  }
  return result;
}

Grid join(const Grid & own, const std::vector<std::pair<const Grid *, Pose2>> & others)
{
  // In cells of `own`: what all the maps cover.
  int left = 0;
  int bottom = 0;
  int right = own.width();
  int top = own.height();
  for (const auto & [other, shift] : others) {
    for (const Cell corner : {Cell{0, 0}, Cell{other->width(), 0}, Cell{0, other->height()},
        Cell{other->width(), other->height()}})
    {
      const Cell c = own.cell(apply(shift, other->centre(corner)));
      left = std::min(left, c.x - 1);
      bottom = std::min(bottom, c.y - 1);
      right = std::max(right, c.x + 2);
      top = std::max(top, c.y + 2);
    }
  }
  const Point corner = own.centre({left, bottom});
  const double half = own.resolution() / 2.0;
  const int width = right - left;
  const int height = top - bottom;
  std::vector<int8_t> cells(
    static_cast<std::size_t>(width) * static_cast<std::size_t>(height), Grid::kUnknown);
  std::vector<Pose2> back;
  for (const auto & [other, shift] : others) {
    back.push_back(inverse(shift));
  }
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const Cell c{x + left, y + bottom};
      int8_t value = own.at(c);
      for (std::size_t i = 0; i < others.size() && value < 0; ++i) {
        value = others[i].first->at(apply(back[i], own.centre(c)));
      }
      cells[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
        static_cast<std::size_t>(x)] = value;
    }
  }
  return {width, height, own.resolution(), {corner.x - half, corner.y - half}, std::move(cells)};
}

std::vector<std::size_t> spread(const std::vector<Point> & places, double apart)
{
  std::vector<std::size_t> kept;
  for (std::size_t i = 0; i < places.size(); ++i) {
    const bool free = std::none_of(
      kept.begin(), kept.end(), [&](std::size_t k) {
        return rover_explore::distance(places[i], places[k]) < apart;
      });
    if (free) {kept.push_back(i);}
  }
  return kept;
}

Fleet::Fleet(std::vector<std::string> robots, RelationParams params)
: names_(std::move(robots)), params_(params)
{
  for (const std::string & name : names_) {
    robots_[name];
  }
}

void Fleet::set_map(const std::string & robot, Grid grid) {robots_.at(robot).map = std::move(grid);}

void Fleet::set_signs(const std::string & robot, Signs signs)
{
  robots_.at(robot).signs = std::move(signs);
}

std::map<std::string, Relation> Fleet::correct()
{
  std::map<std::string, Relation> results;
  std::optional<Grid> common;
  Signs signs;
  for (const std::string & name : names_) {
    Robot & robot = robots_[name];
    if (!robot.map) {continue;}
    if (common) {
      const Relation relation = relate(
        *common, signs, *robot.map, robot.signs, robot.shift, robot.sure, params_);
      robot.shift = relation.shift;
      if (relation.signs > 0 && !(relation.refused && !relation.matched)) {
        robot.sure = relation.shift;
      }
      results.emplace(name, relation);
      common = join(*common, {{&*robot.map, robot.shift}});
    } else {
      common = join(*robot.map, {});
      if (robot.shift.x != 0.0 || robot.shift.y != 0.0 || robot.shift.yaw != 0.0) {
        // The first one is silent since a restart: this one is not turned onto a grid of its own.
        common = join(Grid(1, 1, robot.map->resolution(), {}, {}), {{&*robot.map, robot.shift}});
      }
    }
    for (const auto & [sign, point] : robot.signs) {
      signs.emplace(sign, apply(robot.shift, point));
    }
  }
  return results;
}

void Fleet::reset()
{
  for (auto & [name, robot] : robots_) {
    robot.shift = robot.sure = {};
  }
}

Pose2 Fleet::shift(const std::string & robot) const {return robots_.at(robot).shift;}

Pose2 Fleet::between(const std::string & from, const std::string & to) const
{
  return apply(inverse(shift(to)), shift(from));
}

std::optional<Grid> Fleet::joined(const std::string & robot) const
{
  const Robot & own = robots_.at(robot);
  if (!own.map) {return std::nullopt;}
  std::vector<std::pair<const Grid *, Pose2>> others;
  for (const std::string & name : names_) {
    const Robot & other = robots_.at(name);
    if (name != robot && other.map) {others.emplace_back(&*other.map, between(name, robot));}
  }
  return join(*own.map, others);
}

}  // namespace rover_fleet_map
