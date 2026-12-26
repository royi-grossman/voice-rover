#include "rover_explore/planner.hpp"

#include <algorithm>
#include <array>
#include <numeric>
#include <unordered_set>

namespace rover_explore
{
namespace
{
constexpr int kBins = 36;
constexpr double kBin = 2.0 * M_PI / kBins;
}  // namespace

bool Planner::blacklisted(Point point) const
{
  return std::any_of(
    blacklist_.begin(), blacklist_.end(),
    [&](Point b) {return distance(b, point) <= params_.blacklist_radius;});
}

double Planner::turn_towards(Pose2 robot, Point point) const
{
  return std::abs(wrap(std::atan2(point.y - robot.y, point.x - robot.x) - robot.yaw));
}

std::optional<Goal> Planner::plan(
  const Grid & map, const Grid * costmap, Pose2 robot, bool thorough)
{
  const auto frontiers = find_frontiers(map, params_.min_frontier_length);
  frontier_count_ = frontiers.size();
  const Reachability reach(map, costmap, robot.point());
  stuck_ = reach.stuck();
  // Looking at what is at hand competes with driving off to the unknown: with all frontiers first,
  // the robot crosses the building for slivers and passes signs it never turns its camera to.
  std::vector<Candidate> candidates;
  add_frontiers(frontiers, map, reach, robot, candidates);
  if (params_.inspect_with_camera) {add_viewpoints(map, reach, robot, thorough, candidates);}
  if (candidates.empty()) {return std::nullopt;}
  // One region after the other: what is much further away than the nearest goal waits, however much
  // it shows. Otherwise the robot turns round halfway for something better, and again for the rest.
  const double limit = params_.region + std::min_element(
    candidates.begin(), candidates.end(),
    [](const Candidate & a, const Candidate & b) {return a.travel < b.travel;})->travel;
  const Candidate * best = nullptr;
  for (const Candidate & candidate : candidates) {
    if (candidate.travel <= limit && (!best || candidate.score > best->score)) {best = &candidate;}
  }
  Goal goal = best->goal;
  if (costmap) {goal.stage = stage(goal.pose.point(), map, *costmap, reach);}
  return goal;
}

std::optional<Pose2> Planner::stage(
  const Point & goal, const Grid & map, const Grid & costmap, const Reachability & reach) const
{
  const auto inside = [&](Point p) {
      const Cell c = costmap.cell(p);
      const int margin = static_cast<int>(params_.window_margin / costmap.resolution());
      return c.x >= margin && c.y >= margin && c.x < costmap.width() - margin &&
             c.y < costmap.height() - margin;
    };
  const auto path = reach.path_to(map.cell(goal));
  for (std::size_t i = 1; i < path.size(); ++i) {
    const Point p = map.centre(path[i]);
    if (inside(p)) {continue;}
    const Point last = map.centre(path[i - 1]);
    // Too small a costmap to say, or the robot is at its edge: leave it to Nav2.
    if (i < 2 || *reach.distance_to(path[i - 1]) < 2.0 * params_.blacklist_radius) {break;}
    const Point before = map.centre(path[i - std::min<std::size_t>(i, 10)]);
    return Pose2{last.x, last.y, std::atan2(p.y - before.y, p.x - before.x)};
  }
  return std::nullopt;
}

double Planner::utility(double value, double travel, double turn) const
{
  return std::min(value, params_.max_value) /
         (1.0 + params_.distance_weight * travel + params_.heading_weight * turn);
}

void Planner::add_frontiers(
  const std::vector<Frontier> & frontiers, const Grid & map, const Reachability & reach,
  Pose2 robot, std::vector<Candidate> & candidates) const
{
  for (const Frontier & frontier : frontiers) {
    if (blacklisted(frontier.target)) {continue;}
    const auto cell = reach.nearest(frontier.target, params_.goal_search_radius);
    if (!cell) {continue;}
    const Point goal = map.centre(*cell);
    const double travel = *reach.distance_to(*cell);
    // Arrive facing the unknown, so that the camera looks into it.
    candidates.push_back(
      {Goal{Goal::Kind::kFrontier, {goal.x, goal.y, frontier.heading}, frontier.target,
          frontier.length}, travel,
        utility(params_.size_weight * frontier.length, travel, turn_towards(robot, goal))});
  }
}

std::vector<double> Planner::unseen_by_bearing(
  const Grid & map, Point from, const CameraModel & camera) const
{
  std::vector<double> bins(kBins, 0.0);
  std::unordered_set<Coverage::Key> counted;
  cast_rays(
    map, from, -M_PI, 2.0 * M_PI - 1e-3, camera, coverage_.resolution() / 2.0,
    [&](const Face & face, double bearing) {
      if (coverage_.seen(face) || !counted.insert(coverage_.key(face)).second) {return;}
      if (coverage_.unread_width(map, face, params_.min_unread_width) < params_.min_unread_width) {
        return;
      }
      const int bin = static_cast<int>(std::floor((wrap(bearing) + M_PI) / kBin));
      bins[static_cast<std::size_t>(std::clamp(bin, 0, kBins - 1))] += coverage_.resolution();
    });
  return bins;
}

void Planner::add_viewpoints(
  const Grid & map, const Reachability & reach, Pose2 robot, bool thorough,
  std::vector<Candidate> & candidates) const
{
  const int stride = std::max(
    1, static_cast<int>(std::lround(params_.viewpoint_spacing / map.resolution())));
  const int window = std::max(1, static_cast<int>(params_.camera.fov / kBin));
  for (int y = stride / 2; y < map.height(); y += stride) {
    for (int x = stride / 2; x < map.width(); x += stride) {
      const Cell cell{x, y};
      const auto travel = reach.distance_to(cell);
      const Point from = map.centre(cell);
      if (!travel || blacklisted(from)) {continue;}
      const auto bins = unseen_by_bearing(map, from, params_.camera);
      // Best camera heading: the field-of-view wide run of bins with the most unseen area.
      double gain = 0.0;
      int first = 0;
      for (int start = 0; start < kBins; ++start) {
        double sum = 0.0;
        for (int i = 0; i < window; ++i) {
          sum += bins[static_cast<std::size_t>((start + i) % kBins)];
        }
        if (sum > gain) {
          gain = sum;
          first = start;
        }
      }
      if (gain < params_.min_view_gain) {continue;}
      if (!thorough && gain * params_.way_per_metre < *travel) {continue;}
      const double yaw = wrap(-M_PI + (first + window / 2.0) * kBin);
      candidates.push_back(
        {Goal{Goal::Kind::kViewpoint, {from.x, from.y, yaw}, from, gain}, *travel,
          utility(gain, *travel, turn_towards(robot, from))});
    }
  }
}

double Planner::unknown_around(const Grid & map, Point from) const
{
  int unknown = 0;
  for (int i = 0; i < kBins; ++i) {
    const double bearing = i * kBin;
    for (double r = 0.0; r < params_.camera.range; r += map.resolution()) {
      const Cell cell = map.cell({from.x + r * std::cos(bearing), from.y + r * std::sin(bearing)});
      if (map.free(cell)) {continue;}
      if (map.at(cell) < 0) {++unknown;}
      break;
    }
  }
  return static_cast<double>(unknown) / kBins;
}

bool Planner::worth_looking_round(const Grid & map, Point from) const
{
  if (!params_.inspect_with_camera) {return false;}
  if (unknown_around(map, from) > 0.5) {return true;}
  // Whether a view is good enough to count as read does not matter here: a sign straight behind the
  // robot is worth the turn.
  CameraModel any = params_.camera;
  any.min_incidence = 0.0;
  const auto bins = unseen_by_bearing(map, from, any);
  return std::accumulate(bins.begin(), bins.end(), 0.0) >= params_.min_view_gain;
}

bool Planner::still_useful(const Goal & goal, const Grid & map) const
{
  if (goal.kind == Goal::Kind::kLook) {return true;}
  if (goal.kind == Goal::Kind::kViewpoint) {
    const auto bins = unseen_by_bearing(map, goal.pose.point(), params_.camera);
    double remaining = 0.0;
    for (int i = 0; i < kBins; ++i) {
      const double bearing = -M_PI + (i + 0.5) * kBin;
      if (std::abs(wrap(bearing - goal.pose.yaw)) <= params_.camera.fov / 2.0) {
        remaining += bins[static_cast<std::size_t>(i)];
      }
    }
    return remaining >= std::max(0.5 * params_.min_view_gain, 0.3 * goal.gain);
  }
  const auto frontiers = find_frontiers(map, params_.min_frontier_length);
  return std::any_of(
    frontiers.begin(), frontiers.end(), [&](const Frontier & f) {
      return std::any_of(
        f.cells.begin(), f.cells.end(),
        [&](Point p) {return distance(p, goal.target) <= params_.blacklist_radius;});
    });
}

}  // namespace rover_explore
