// How the maps of two robots lie to each other, and one grid from several. ROS-free.
//
// Every robot has its own SLAM. They start in one frame, but each map drifts by itself. The racks of
// a hall look alike, so a match of two maps can be a whole aisle off and still fit perfectly. A sign
// exists once: what both robots have read says which match is the right one.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "rover_explore/grid.hpp"

namespace rover_fleet_map
{

using rover_explore::Cell;
using rover_explore::Grid;
using rover_explore::Point;
using rover_explore::Pose2;

/// A pose taken as a motion: where a point of one map lies on another.
[[nodiscard]] Point apply(const Pose2 & motion, Point point);
[[nodiscard]] Pose2 apply(const Pose2 & motion, const Pose2 & pose);
[[nodiscard]] Pose2 inverse(const Pose2 & motion);

/// Where each sign hangs, by its name.
using Signs = std::map<std::string, Point>;

struct RelationParams
{
  double reach{0.4};          ///< m; an obstacle further from any on the other map has no partner.
  double fit{0.12};           ///< m; so near to one, it counts as matched.
  double min_share{0.5};      ///< Of the obstacles on floor both know that have to be matched.
  std::size_t min_cells{120};  ///< Obstacle cells there, fewer say nothing.
  double sign_limit{0.4};     ///< m between the two places of one sign, as each robot sees it.
  double max_drift{0.6};      ///< m; without a common sign the maps moved apart no further than this.
  double max_turn{0.06};      ///< rad, likewise.
};

struct Relation
{
  Pose2 shift;             ///< From the second map to the first.
  bool matched{false};     ///< The walls agree there. If not, it is only the signs, or the last one.
  bool refused{false};     ///< The walls fitted somewhere else, but the signs do not.
  double share{0.0};       ///< Of the obstacles that are matched.
  std::size_t signs{0};    ///< Read by both.
};

/// Corrects the relation of two maps. `now` is what it was, `sure` the last one that signs have
/// confirmed, or the one they started with.
[[nodiscard]] Relation relate(
  const Grid & first, const Signs & first_signs, const Grid & second, const Signs & second_signs,
  Pose2 now, Pose2 sure, const RelationParams & params = {});

/// `own` with what the other maps know and it does not. Each comes with its shift onto `own`. The
/// cells stay where they are, the map grows.
[[nodiscard]] Grid join(
  const Grid & own, const std::vector<std::pair<const Grid *, Pose2>> & others);

/// Which of these places to keep so that none lies nearer than `apart` to another one, and every
/// one left out lies nearer than that to one kept. Earlier ones go first. So their number depends on
/// the floor, not on how often it was driven over.
[[nodiscard]] std::vector<std::size_t> spread(const std::vector<Point> & places, double apart);

/// Keeps the relations of any number of robots to the first of them.
class Fleet
{
public:
  explicit Fleet(std::vector<std::string> robots, RelationParams params = {});

  void set_map(const std::string & robot, Grid grid);
  void set_signs(const std::string & robot, Signs signs);
  /// Compares every map with those before it.
  /// Returns for each compared robot what came of it.
  std::map<std::string, Relation> correct();
  /// All robots have loaded the same map.
  void reset();

  /// From the map of `robot` to the common one.
  [[nodiscard]] Pose2 shift(const std::string & robot) const;
  /// From the map of one robot to that of another.
  [[nodiscard]] Pose2 between(const std::string & from, const std::string & to) const;
  /// What all know, on the map of `robot`; nothing if it has none yet.
  [[nodiscard]] std::optional<Grid> joined(const std::string & robot) const;
  [[nodiscard]] const std::vector<std::string> & robots() const {return names_;}

private:
  struct Robot
  {
    std::optional<Grid> map;
    Signs signs;
    Pose2 shift;
    Pose2 sure;
  };

  std::vector<std::string> names_;
  RelationParams params_;
  std::map<std::string, Robot> robots_;
};

}  // namespace rover_fleet_map
