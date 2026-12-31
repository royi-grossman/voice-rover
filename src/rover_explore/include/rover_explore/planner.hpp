// Chooses where to drive next: a frontier or a place the camera has not looked at. ROS-free.
#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "rover_explore/coverage.hpp"
#include "rover_explore/frontier.hpp"
#include "rover_explore/grid.hpp"

namespace rover_explore
{

struct PlannerParams
{
  double min_frontier_length{0.5};  ///< Shorter frontiers are noise or gaps under furniture.
  double size_weight{2.0};          ///< Value of a metre of frontier, against one of unread wall.
  double distance_weight{0.6};      ///< Penalty per metre of path.
  double heading_weight{0.4};       ///< Penalty per radian of turning towards the goal.
  double max_value{1e9};            ///< More metres than this do not make a goal more attractive.
  double goal_search_radius{0.8};   ///< How far the driving goal may be from its frontier.
  double blacklist_radius{0.5};
  bool inspect_with_camera{true};   ///< Also score viewpoints for the camera.
  CameraModel camera{};
  double viewpoint_spacing{0.5};    ///< Lattice of candidate viewpoints.
  double min_view_gain{0.4};        ///< Metres of wall face a viewpoint must newly show.
  double min_unread_width{0.0};     ///< Narrower unread stretches of a wall do not count.
  double drift{0.1};                ///< Walls that move this far in the map stay read.
  double region{1e9};               ///< Goals this much further away than the nearest one wait.
  double way_per_metre{1e9};        ///< Metres of way that a metre of unread wall is worth.
  double passage{0.0};              ///< Unknown floor behind a narrower edge has to be worth it too.
  double window_margin{5.0};        ///< Drive in stages that end this far inside the costmap.
  bool read_on_the_way{false};      ///< Count what the camera reads while driving, see add_way().
  double stop_cost{1.0};            ///< Effort of a goal besides the way to it.
  double arrival_weight{0.0};       ///< Penalty per radian of turning at the goal.
  double leave{0.3};                ///< A goal is done once this share of its view is left.
  double share_radius{8.0};     ///< Around another robot's goal, others have a reason to go elsewhere.
  double share_weight{12.0};    ///< At that goal, as if the way there were this much longer.
  double nearer_weight{1.0};    ///< Per metre that another robot is nearer to a goal, up to share_radius.
  double claim_radius{1.5};     ///< This close to another robot's goal there is nothing to do.
  double keep{1.3};                 ///< How much better another goal must be to change on the way.
};

/// Another robot that explores the same building, as far as this one has heard from it.
struct Other
{
  Point position;
  std::optional<Point> goal{};  ///< Where it is driving.
  bool first{false};            ///< It goes if both are equally near.
};

struct Goal
{
  enum class Kind {kFrontier, kViewpoint, kLook};  ///< kLook: turn on the spot.

  Kind kind{Kind::kFrontier};
  Pose2 pose;            ///< Where to drive.
  Point target;          ///< Frontier point or blacklist key this goal is meant to resolve.
  double gain{0.0};      ///< Frontier length or newly readable wall face, metres.
  std::optional<Pose2> stage{};  ///< Drive here first: the way leaves what Nav2 can plan in.
  std::vector<Face> faces{};     ///< Unread wall it shows on the way and at the end, if counted.
};

class Planner
{
public:
  explicit Planner(PlannerParams params = {})
  : params_(params), coverage_(0.2, params.drift) {}

  /// `thorough`: also drive for leftovers that are not worth their way (way_per_metre).
  [[nodiscard]] std::optional<Goal> plan(
    const Grid & map, const Grid * costmap, Pose2 robot, bool thorough = true);
  /// Another goal, if from here it is clearly better than the one the robot is driving to.
  [[nodiscard]] std::optional<Goal> better(
    const Grid & map, const Grid * costmap, Pose2 robot, const Goal & current);
  /// Whether the last plan() failed because the robot had nowhere to start from.
  [[nodiscard]] bool stuck() const {return stuck_;}
  /// False once driving on would teach nothing: the frontier is gone or the view already seen.
  [[nodiscard]] bool still_useful(const Goal & goal, const Grid & map) const;

  /// Whether a turn on the spot would show enough unread wall to be worth it, or the map does not
  /// say yet: before the robot has moved, SLAM has a single scan, which is hardly a wall.
  [[nodiscard]] bool worth_looking_round(const Grid & map, Point from) const;

  void observe(const Grid & map, Pose2 camera) {coverage_.observe(map, camera, params_.camera);}
  void blacklist(Point point) {blacklist_.push_back(point);}
  void clear_blacklist() {blacklist_.clear();}
  [[nodiscard]] const std::vector<Point> & given_up() const {return blacklist_;}
  /// The robots that explore with this one. Not one that has fallen silent: what it wanted is free.
  void set_others(std::vector<Other> others) {others_ = std::move(others);}
  /// Walls that another robot has read, and goals it could not get to or has done.
  void hear(const std::string & robot, const std::vector<Face> & read, std::vector<Point> given_up)
  {
    coverage_.hear(robot, read);
    others_blacklists_[robot] = std::move(given_up);
  }
  /// Whether the last plan() left something out because another robot is on its way there.
  [[nodiscard]] bool claimed() const {return claimed_;}
  [[nodiscard]] std::size_t frontier_count() const {return frontier_count_;}
  [[nodiscard]] const Coverage & coverage() const {return coverage_;}

private:
  [[nodiscard]] bool blacklisted(Point point) const;
  /// How far the other robots are from everything. Before every decision.
  void look_at_others(const Grid & map);
  /// The way to a goal, made longer for what another robot is as well placed to do; none if one is
  /// already on its way there.
  [[nodiscard]] std::optional<double> shared(Point goal, double travel) const;
  struct Candidate
  {
    Goal goal;
    double travel{0.0};
    double score{0.0};
  };
  void add_frontiers(
    const std::vector<Frontier> & frontiers, const Grid & map, const Reachability & reach,
    Pose2 robot, bool thorough, std::vector<Candidate> & candidates) const;
  /// Where the way to `goal` comes too close to the edge of the costmap, if it does.
  [[nodiscard]] std::optional<Pose2> stage(
    const Point & goal, const Grid & map, const Grid & costmap, const Reachability & reach) const;
  /// Adds what the camera reads on the way to the goal, and turns at its end only if that shows
  /// enough. A viewpoint on its own is judged as if the robot drove there with its eyes closed.
  void add_way(
    const Grid & map, const Reachability & reach, Pose2 robot, bool fixed_yaw,
    Candidate & candidate) const;
  /// The candidate to drive to, with its way counted if that is switched on.
  [[nodiscard]] const Candidate * choose(
    const Grid & map, const Reachability & reach, Pose2 robot,
    std::vector<Candidate> & candidates) const;
  void add_viewpoints(
    const Grid & map, const Reachability & reach, Pose2 robot, bool thorough,
    std::vector<Candidate> & candidates) const;
  /// What a goal shows, in metres, per effort of getting there: frontiers and viewpoints alike.
  [[nodiscard]] double utility(double value, double travel, double turn) const;
  /// Unread wall face (m) per 10 degree bearing bin around `from`.
  /// Share of the directions in which the map ends before the camera's range does.
  [[nodiscard]] double unknown_around(const Grid & map, Point from) const;
  [[nodiscard]] std::vector<double> unseen_by_bearing(
    const Grid & map, Point from, const CameraModel & camera) const;
  [[nodiscard]] bool unread(const Grid & map, const Face & face) const;
  [[nodiscard]] double turn_towards(Pose2 robot, Point point) const;

  PlannerParams params_;
  Coverage coverage_;
  std::vector<Point> blacklist_;
  std::unordered_map<std::string, std::vector<Point>> others_blacklists_;
  std::vector<Other> others_;
  std::vector<Reachability> theirs_;  ///< In the order of others_.
  mutable bool claimed_{false};
  mutable std::unordered_map<std::size_t, bool> unread_;  ///< By cell and side, for one decision.
  std::size_t frontier_count_{0};
  bool stuck_{false};
};

/// Detects a robot that has neither moved nor turned for too long.
class ProgressMonitor
{
public:
  explicit ProgressMonitor(double timeout = 20.0, double min_distance = 0.25, double min_turn = 0.6)
  : timeout_(timeout), min_distance_(min_distance), min_turn_(min_turn) {}

  void reset(Pose2 pose, double now)
  {
    anchor_ = pose;
    since_ = now;
  }

  [[nodiscard]] bool stalled(Pose2 pose, double now)
  {
    if (distance(pose.point(), anchor_.point()) >= min_distance_ ||
      std::abs(wrap(pose.yaw - anchor_.yaw)) >= min_turn_)
    {
      reset(pose, now);
    }
    return now - since_ > timeout_;
  }

private:
  double timeout_;
  double min_distance_;
  double min_turn_;
  Pose2 anchor_{};
  double since_{0.0};
};

}  // namespace rover_explore
