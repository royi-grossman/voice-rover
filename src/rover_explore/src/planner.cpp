#include "rover_explore/planner.hpp"

#include <algorithm>
#include <array>
#include <limits>
#include <numeric>
#include <unordered_set>
#include <utility>

namespace rover_explore
{
namespace
{
constexpr int kBins = 36;
constexpr double kBin = 2.0 * M_PI / kBins;
constexpr std::size_t kShortlist = 40;
}  // namespace

bool Planner::blacklisted(Point point) const
{
  const auto listed = [&](const std::vector<Point> & points) {
      return std::any_of(
        points.begin(), points.end(),
        [&](Point b) {return distance(b, point) <= params_.blacklist_radius;});
    };
  return listed(blacklist_) || std::any_of(
    others_blacklists_.begin(), others_blacklists_.end(),
    [&](const auto & robot) {return listed(robot.second);});
}

void Planner::look_at_others(const Grid & map)
{
  claimed_ = false;
  theirs_.clear();
  // Without this robot's costmap: it has no room where the other one stands.
  for (const Other & other : others_) {
    theirs_.emplace_back(map, nullptr, other.position);
  }
}

std::optional<double> Planner::shared(Point goal, double travel) const
{
  double longer = 0.0;
  for (std::size_t i = 0; i < others_.size(); ++i) {
    const Other & other = others_[i];
    const auto way = [&](Point p) {
        const auto cell = theirs_[i].nearest(p, params_.goal_search_radius);
        return cell ? *theirs_[i].distance_to(*cell) : distance(other.position, p);
      };
    if (other.goal) {
      const double gap = distance(*other.goal, goal);
      if (gap < params_.share_radius) {
        const double ahead = travel - way(*other.goal);
        if (ahead > 0.0 || (ahead == 0.0 && other.first)) {
          if (gap < params_.claim_radius) {
            claimed_ = true;
            return std::nullopt;
          }
          longer += params_.share_weight * (1.0 - gap / params_.share_radius);
        }
      }
    }
    longer += params_.nearer_weight * std::clamp(travel - way(goal), 0.0, params_.share_radius);
  }
  return travel + longer;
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
  unread_.clear();
  look_at_others(map);
  const Reachability reach(map, costmap, robot.point());
  stuck_ = reach.stuck();
  // Looking at what is at hand competes with driving off to the unknown: with all frontiers first,
  // the robot crosses the building for slivers and passes signs it never turns its camera to.
  std::vector<Candidate> candidates;
  add_frontiers(frontiers, map, reach, robot, thorough, candidates);
  if (params_.inspect_with_camera) {add_viewpoints(map, reach, robot, thorough, candidates);}
  const Candidate * best = choose(map, reach, robot, candidates);
  if (!best) {return std::nullopt;}
  Goal goal = best->goal;
  if (costmap) {goal.stage = stage(goal.pose.point(), map, *costmap, reach);}
  return goal;
}

const Planner::Candidate * Planner::choose(
  const Grid & map, const Reachability & reach, Pose2 robot,
  std::vector<Candidate> & candidates) const
{
  if (candidates.empty()) {return nullptr;}
  // One region after the other: what is much further away than the nearest goal waits, however much
  // it shows. Otherwise the robot turns round halfway for something better, and again for the rest.
  const double limit = params_.region + std::min_element(
    candidates.begin(), candidates.end(),
    [](const Candidate & a, const Candidate & b) {return a.travel < b.travel;})->travel;
  candidates.erase(
    std::remove_if(
      candidates.begin(), candidates.end(),
      [&](const Candidate & c) {return c.travel > limit;}), candidates.end());
  const auto worse = [](const Candidate & a, const Candidate & b) {return a.score < b.score;};
  if (params_.read_on_the_way) {
    // Following every way would take too long: only those of the goals that look best without.
    if (candidates.size() > kShortlist) {
      std::nth_element(
        candidates.begin(), candidates.begin() + kShortlist, candidates.end(),
        [&](const Candidate & a, const Candidate & b) {return worse(b, a);});
      candidates.resize(kShortlist);
    }
    for (Candidate & candidate : candidates) {
      add_way(map, reach, robot, false, candidate);
    }
  }
  return &*std::max_element(candidates.begin(), candidates.end(), worse);
}

void Planner::add_way(
  const Grid & map, const Reachability & reach, Pose2 robot, bool fixed_yaw,
  Candidate & candidate) const
{
  Goal & goal = candidate.goal;
  std::unordered_set<Coverage::Key> counted;
  goal.faces.clear();
  const auto look = [&](Pose2 from) {
      cast_rays(
        map, from.point(), from.yaw - params_.camera.fov / 2.0, params_.camera.fov, params_.camera,
        coverage_.resolution() / 2.0, [&](const Face & face, double) {
          if (counted.count(coverage_.key(face)) == 0 && unread(map, face)) {
            counted.insert(coverage_.key(face));
            goal.faces.push_back(face);
          }
        });
    };
  const auto path = reach.path_to(map.cell(goal.pose.point()));
  const auto every = static_cast<std::size_t>(std::max(1.0, std::round(0.3 / map.resolution())));
  double arrival = robot.yaw;
  for (std::size_t i = every; i < path.size(); i += every) {
    // Over a longer piece, as the path of cells is jagged and the robot's is not.
    const Point back = map.centre(path[i - std::min(i, 2 * every)]);
    const Point here = map.centre(path[i]);
    arrival = std::atan2(here.y - back.y, here.x - back.x);
    look({here.x, here.y, arrival});
  }
  const double on_the_way = static_cast<double>(goal.faces.size()) * coverage_.resolution();
  const double frontier =
    goal.kind == Goal::Kind::kFrontier ? params_.size_weight * goal.gain : 0.0;
  const double turn = turn_towards(robot, path.size() > 2 * every ?
    map.centre(path[2 * every]) : goal.pose.point());
  const auto score = [&](double more, double yaw) {
      return std::min(frontier + on_the_way + more, params_.max_value) /
             (params_.stop_cost + params_.distance_weight * candidate.travel +
             params_.heading_weight * turn +
             params_.arrival_weight * std::abs(wrap(yaw - arrival)));
    };
  if (goal.kind == Goal::Kind::kFrontier) {
    candidate.score = score(0.0, arrival);  // gone before the robot is there, as a rule
    return;
  }
  if (!fixed_yaw) {
    std::vector<double> bins(kBins, 0.0);
    std::unordered_set<Coverage::Key> here;
    cast_rays(
      map, goal.pose.point(), -M_PI, 2.0 * M_PI - 1e-3, params_.camera,
      coverage_.resolution() / 2.0, [&](const Face & face, double bearing) {
        const auto key = coverage_.key(face);
        if (counted.count(key) != 0 || here.count(key) != 0 || !unread(map, face)) {return;}
        here.insert(key);
        const int bin = static_cast<int>(std::floor((wrap(bearing) + M_PI) / kBin));
        bins[static_cast<std::size_t>(std::clamp(bin, 0, kBins - 1))] += coverage_.resolution();
      });
    const int window = std::max(1, static_cast<int>(params_.camera.fov / kBin));
    goal.pose.yaw = arrival;
    double best = score(0.0, arrival);
    for (int start = 0; start < kBins; ++start) {
      double sum = 0.0;
      for (int i = 0; i < window; ++i) {
        sum += bins[static_cast<std::size_t>((start + i) % kBins)];
      }
      const double yaw = wrap(-M_PI + (start + window / 2.0) * kBin);
      if (sum >= params_.min_view_gain / 2.0 && score(sum, yaw) > best) {
        best = score(sum, yaw);
        goal.pose.yaw = yaw;
      }
    }
  }
  look(goal.pose);
  goal.gain = static_cast<double>(goal.faces.size()) * coverage_.resolution();
  candidate.score = score(goal.gain - on_the_way, goal.pose.yaw);
}

std::optional<Goal> Planner::better(
  const Grid & map, const Grid * costmap, Pose2 robot, const Goal & current)
{
  if (current.kind == Goal::Kind::kLook) {return std::nullopt;}
  if (!params_.read_on_the_way || current.kind != Goal::Kind::kViewpoint) {
    // Not compared, only given up if another robot will be there first.
    if (others_.empty()) {return std::nullopt;}
    look_at_others(map);
    const Reachability way(map, costmap, robot.point());
    const auto travel = way.distance_to(map.cell(current.pose.point()));
    if (!travel || shared(current.target, *travel)) {return std::nullopt;}
    return plan(map, costmap, robot, false);
  }
  const Reachability reach(map, costmap, robot.point());
  const auto travel = reach.distance_to(map.cell(current.pose.point()));
  if (!travel) {return std::nullopt;}
  unread_.clear();
  look_at_others(map);
  const auto shared_travel = shared(current.pose.point(), *travel);
  Candidate now{current, shared_travel.value_or(*travel), 0.0};
  add_way(map, reach, robot, true, now);
  if (!shared_travel) {now.score = 0.0;}  // another robot will be there first
  std::vector<Candidate> candidates;
  const auto frontiers = find_frontiers(map, params_.min_frontier_length);
  add_frontiers(frontiers, map, reach, robot, false, candidates);
  add_viewpoints(map, reach, robot, false, candidates);
  const Candidate * best = choose(map, reach, robot, candidates);
  if (!best || best->score <= params_.keep * now.score) {return std::nullopt;}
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
         (params_.stop_cost + params_.distance_weight * travel + params_.heading_weight * turn);
}

void Planner::add_frontiers(
  const std::vector<Frontier> & frontiers, const Grid & map, const Reachability & reach,
  Pose2 robot, bool thorough, std::vector<Candidate> & candidates) const
{
  for (const Frontier & frontier : frontiers) {
    if (blacklisted(frontier.target)) {continue;}
    const auto cell = reach.nearest(frontier.target, params_.goal_search_radius);
    if (!cell) {continue;}
    const Point goal = map.centre(*cell);
    const double travel = *reach.distance_to(*cell);
    // The robot does not fit through a short edge: a corner behind a pallet, not a room.
    if (!thorough && frontier.length < params_.passage &&
      frontier.length * params_.way_per_metre < travel)
    {
      continue;
    }
    const auto effort = shared(frontier.target, travel);
    if (!effort) {continue;}
    // Arrive facing the unknown, so that the camera looks into it.
    candidates.push_back(
      {Goal{Goal::Kind::kFrontier, {goal.x, goal.y, frontier.heading}, frontier.target,
          frontier.length}, *effort,
        utility(params_.size_weight * frontier.length, *effort, turn_towards(robot, goal))});
  }
}

bool Planner::unread(const Grid & map, const Face & face) const
{
  const std::size_t side = coverage_.key(face) & 3U;
  const auto [known, added] =
    unread_.try_emplace(4 * map.index(map.cell(face.centre)) + side, false);
  if (added) {
    known->second = !coverage_.seen(face) &&
      coverage_.unread_width(map, face, params_.min_unread_width) >= params_.min_unread_width;
  }
  return known->second;
}

std::vector<double> Planner::unseen_by_bearing(
  const Grid & map, Point from, const CameraModel & camera) const
{
  std::vector<double> bins(kBins, 0.0);
  std::unordered_set<Coverage::Key> counted;
  cast_rays(
    map, from, -M_PI, 2.0 * M_PI - 1e-3, camera, coverage_.resolution() / 2.0,
    [&](const Face & face, double bearing) {
      if (counted.count(coverage_.key(face)) != 0 || !unread(map, face)) {return;}
      counted.insert(coverage_.key(face));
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
  // The nearest first: what is a region further away than the first find will not be chosen.
  std::vector<std::pair<double, Cell>> lattice;
  for (int y = stride / 2; y < map.height(); y += stride) {
    for (int x = stride / 2; x < map.width(); x += stride) {
      if (const auto travel = reach.distance_to(Cell{x, y})) {
        lattice.push_back({*travel, Cell{x, y}});
      }
    }
  }
  std::stable_sort(
    lattice.begin(), lattice.end(), [](const auto & a, const auto & b) {return a.first < b.first;});
  double nearest = std::numeric_limits<double>::infinity();
  for (const Candidate & candidate : candidates) {
    nearest = std::min(nearest, candidate.travel);
  }
  for (const auto & [travel, cell] : lattice) {
    if (travel > nearest + params_.region) {break;}
    const Point from = map.centre(cell);
    if (blacklisted(from)) {continue;}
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
    if (!thorough && gain * params_.way_per_metre < travel) {continue;}
    const auto effort = shared(from, travel);
    if (!effort) {continue;}
    const double yaw = wrap(-M_PI + (first + window / 2.0) * kBin);
    nearest = std::min(nearest, *effort);
    candidates.push_back(
      {Goal{Goal::Kind::kViewpoint, {from.x, from.y, yaw}, from, gain}, *effort,
        utility(gain, *effort, turn_towards(robot, from))});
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
  unread_.clear();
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
  if (goal.kind == Goal::Kind::kViewpoint && !goal.faces.empty()) {
    // What was a person is gone and not there to be read. A wall may have moved by a cell.
    const auto left = std::count_if(
      goal.faces.begin(), goal.faces.end(), [&](const Face & face) {
        if (coverage_.seen(face)) {return false;}
        const Cell cell = map.cell(face.centre);
        for (int y = -1; y <= 1; ++y) {
          for (int x = -1; x <= 1; ++x) {
            if (map.at(Cell{cell.x + x, cell.y + y}) >= Grid::kOccupied) {return true;}
          }
        }
        return false;
      });
    return static_cast<double>(left) * coverage_.resolution() >=
           std::max(0.5 * params_.min_view_gain, params_.leave * goal.gain);
  }
  if (goal.kind == Goal::Kind::kViewpoint) {
    unread_.clear();
    const auto bins = unseen_by_bearing(map, goal.pose.point(), params_.camera);
    double remaining = 0.0;
    for (int i = 0; i < kBins; ++i) {
      const double bearing = -M_PI + (i + 0.5) * kBin;
      if (std::abs(wrap(bearing - goal.pose.yaw)) <= params_.camera.fov / 2.0) {
        remaining += bins[static_cast<std::size_t>(i)];
      }
    }
    return remaining >= std::max(0.5 * params_.min_view_gain, params_.leave * goal.gain);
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
