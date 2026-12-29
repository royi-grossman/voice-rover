// The set of places learned so far. ROS-free.
#pragma once

#include <deque>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "rover_places/anchor.hpp"
#include "rover_places/sighting.hpp"
#include "rover_places/standing.hpp"

namespace rover_places
{

/// Values of rover_interfaces/msg/Place.source.
enum class Source : std::uint8_t {kTag = 0, kVoice = 1, kStart = 2};

struct Place
{
  std::string name;
  Pose2 pose;
  Source source{Source::kTag};
  std::uint32_t observations{0};
  double sign_distance{0.0};  ///< From the pose straight ahead to the sign, 0 without one.
  std::optional<Pose2> other;  ///< Where to stand before the other face of the sign.
  double other_distance{0.0};  ///< From there to the sign.
};

struct RegistryParams
{
  std::size_t min_sightings{5};    ///< Consistent views needed before a place is announced.
  std::size_t max_sightings{100};  ///< Per tag; the oldest are forgotten.
  double cluster_radius{0.5};      ///< Views further apart than this do not agree.
  double cluster_angle{0.8};       ///< Nor do views whose normals differ by more (radians).
  double switch_ratio{1.5};        ///< Evidence needed to abandon the face in use.
  StandingParams standing{};
  std::set<int> squares{};         ///< The signs with a square for boxes in front of them.
  DockParams dock{};
};

struct TagEstimate
{
  Point tag;
  Point normal;
  std::size_t count{0};
  double weight{0.0};
};

class Registry
{
public:
  explicit Registry(std::map<int, std::string> names, RegistryParams params = {})
  : names_(std::move(names)), params_(params) {}

  /// Returns false for unknown ids and for views that repeat the previous one.
  bool add_sighting(int id, Sighting sighting);
  /// Stores a pose under a name; it takes precedence over a sign of the same name.
  void set_place(const std::string & name, Pose2 pose, Source source);
  /// Something was put down in front of the sign with this name, by the robot standing at `from`:
  /// from now on the place is before that face, however often the other one is seen. False if the
  /// face is not known.
  bool keep(const std::string & name, Pose2 from);
  /// New node positions from SLAM. Everything stored moves with the nodes around it.
  void set_graph(PoseGraph graph);

  /// Lets go of the pose graph: everything stays where it now is, and is anchored anew to the next
  /// graph. For a SLAM that was set back, whose node numbers will be used again.
  void detach();

  /// Forgets everything: the map it was measured in has been replaced.
  void clear() {tags_.clear(); stored_.clear(); graph_ = {};}
  /// Best agreeing group of views of a tag, once it is large enough.
  [[nodiscard]] std::optional<TagEstimate> estimate(int id) const;
  /// All places, with standing poses checked against `map`.
  [[nodiscard]] std::vector<Place> places(const rover_explore::Grid * map);
  /// The charging pose at a sign, once places() has found free space on one side of it. With `now`
  /// the sign is where that view saw it, for the last metre. The direction always comes from all
  /// views: a single one from close by is good to millimetres in position but not in angle.
  [[nodiscard]] std::optional<Pose2> dock(
    int id, const std::optional<Sighting> & now = std::nullopt) const;

private:
  /// All agreeing groups of views of a tag that are large enough: its faces.
  [[nodiscard]] std::vector<TagEstimate> faces(int id) const;

  struct Tag
  {
    std::deque<Sighting> sightings;
    std::optional<Point> face;       ///< Normal of the face last chosen.
    std::optional<Point> kept;       ///< Normal of the face with boxes in front of it.
    std::optional<Pose2> standing;   ///< Kept while nothing better is free.
    Anchor standing_anchor;
  };
  struct Stored
  {
    Pose2 pose;
    Source source{Source::kVoice};
    Anchor anchor;
  };

  std::map<int, std::string> names_;
  RegistryParams params_;
  std::map<int, Tag> tags_;
  std::map<std::string, Stored> stored_;
  PoseGraph graph_;
};

}  // namespace rover_places
