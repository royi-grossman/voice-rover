#include "rover_places/registry.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace rover_places
{
namespace
{

double angle_between(Point a, Point b)
{
  return std::abs(std::atan2(a.x * b.y - a.y * b.x, a.x * b.x + a.y * b.y));
}

double weighted_median(std::vector<std::pair<double, double>> values_and_weights)
{
  std::sort(values_and_weights.begin(), values_and_weights.end());
  double total = 0.0;
  for (const auto & [value, weight] : values_and_weights) {
    total += weight;
  }
  double running = 0.0;
  for (const auto & [value, weight] : values_and_weights) {
    running += weight;
    if (running >= total / 2.0) {return value;}
  }
  return values_and_weights.back().first;
}

struct Cluster
{
  Point tag;     // of the first member
  Point normal;  // of the first member
  std::vector<std::pair<double, double>> x;
  std::vector<std::pair<double, double>> y;
  Point normal_sum{};
  double weight{0.0};

  TagEstimate summarise() const
  {
    const double length = std::hypot(normal_sum.x, normal_sum.y);
    return {{weighted_median(x), weighted_median(y)},
      {normal_sum.x / length, normal_sum.y / length}, x.size(), weight};
  }
};

}  // namespace

bool Registry::add_sighting(int id, Sighting sighting)
{
  if (names_.count(id) == 0) {return false;}
  auto & tag = tags_[id];
  auto & sightings = tag.sightings;
  // A parked robot sees the same picture over and over: that is one opinion, not many.
  if (!sightings.empty()) {
    const Sighting & last = sightings.back();
    if (sighting.stamp - last.stamp < 1.0 &&
      rover_explore::distance(sighting.camera.point(), last.camera.point()) < 0.05 &&
      std::abs(rover_explore::wrap(sighting.camera.yaw - last.camera.yaw)) < 0.05)
    {
      return false;
    }
  }
  sighting.anchor.attach(graph_, sighting.camera.point());
  sightings.push_back(std::move(sighting));
  if (sightings.size() > params_.max_sightings) {
    // The oldest goes. Not one of a face that is kept, while there are others.
    const auto oldest = std::find_if(
      sightings.begin(), std::prev(sightings.end()), [&](const Sighting & s) {
        const Point normal = s.anchor.correction(graph_).rotate(s.normal);
        return !tag.kept || angle_between(normal, *tag.kept) > params_.cluster_angle;
      });
    sightings.erase(oldest == std::prev(sightings.end()) ? sightings.begin() : oldest);
  }
  return true;
}

void Registry::set_place(const std::string & name, Pose2 pose, Source source)
{
  Stored stored{pose, source, {}};
  stored.anchor.attach(graph_, pose.point());
  stored_[name] = std::move(stored);
}

void Registry::set_graph(PoseGraph graph)
{
  graph_ = std::move(graph);
  // Anything measured before SLAM published its first graph is anchored now.
  for (auto & [id, tag] : tags_) {
    for (auto & s : tag.sightings) {
      if (s.anchor.empty()) {s.anchor.attach(graph_, s.camera.point());}
    }
  }
  for (auto & [name, stored] : stored_) {
    if (stored.anchor.empty()) {stored.anchor.attach(graph_, stored.pose.point());}
  }
  for (auto & [id, tag] : tags_) {
    if (tag.standing && tag.standing_anchor.empty()) {
      tag.standing_anchor.attach(graph_, tag.standing->point());
    }
  }
}

void Registry::detach()
{
  for (auto & [id, tag] : tags_) {
    for (auto & s : tag.sightings) {
      const Rigid2 fix = s.anchor.correction(graph_);
      s.tag = fix.apply(s.tag);
      s.normal = fix.rotate(s.normal);
      s.camera = fix.apply(s.camera);
      s.anchor = {};
    }
    if (tag.standing) {
      tag.standing = tag.standing_anchor.correction(graph_).apply(*tag.standing);
      tag.standing_anchor = {};
    }
  }
  for (auto & [name, stored] : stored_) {
    stored.pose = stored.anchor.correction(graph_).apply(stored.pose);
    stored.anchor = {};
  }
  graph_ = {};
}

bool Registry::keep(const std::string & name, Pose2 from)
{
  for (auto & [id, tag] : tags_) {
    if (names_.at(id) != name) {continue;}
    for (const TagEstimate & face : faces(id)) {
      const double before =
        (from.x - face.tag.x) * face.normal.x + (from.y - face.tag.y) * face.normal.y;
      if (before <= 0.0) {continue;}
      if (!tag.face || angle_between(*tag.face, face.normal) > params_.cluster_angle) {
        tag.standing = from;
        tag.standing_anchor.attach(graph_, from.point());
      }
      tag.face = tag.kept = face.normal;
      return true;
    }
  }
  return false;
}

std::vector<TagEstimate> Registry::faces(int id) const
{
  const auto found = tags_.find(id);
  if (found == tags_.end()) {return {};}

  std::vector<Cluster> clusters;
  for (const Sighting & s : found->second.sightings) {
    const Rigid2 fix = s.anchor.correction(graph_);
    const Point tag = fix.apply(s.tag);
    const Point normal = fix.rotate(s.normal);
    auto cluster = std::find_if(
      clusters.begin(), clusters.end(), [&](const Cluster & c) {
        return rover_explore::distance(c.tag, tag) <= params_.cluster_radius &&
               angle_between(c.normal, normal) <= params_.cluster_angle;
      });
    if (cluster == clusters.end()) {
      clusters.push_back({tag, normal, {}, {}, {}, 0.0});
      cluster = std::prev(clusters.end());
    }
    cluster->x.emplace_back(tag.x, s.weight);
    cluster->y.emplace_back(tag.y, s.weight);
    cluster->normal_sum.x += s.weight * normal.x;
    cluster->normal_sum.y += s.weight * normal.y;
    cluster->weight += s.weight;
  }

  std::vector<TagEstimate> result;
  for (const Cluster & c : clusters) {
    if (c.x.size() >= params_.min_sightings) {result.push_back(c.summarise());}
  }
  return result;
}

std::optional<TagEstimate> Registry::estimate(int id) const
{
  const auto found = tags_.find(id);
  if (found == tags_.end()) {return std::nullopt;}
  // Signs have two faces: stay with the one that boxes stand in front of, or else with the one in
  // use unless the other is clearly better known.
  const Tag & tag = found->second;
  const auto same = [&](const TagEstimate & e, const std::optional<Point> & normal) {
      return normal && angle_between(e.normal, *normal) <= params_.cluster_angle;
    };
  const auto score = [&](const TagEstimate & e) {
      return std::make_pair(
        same(e, tag.kept), e.weight * (same(e, tag.face) ? params_.switch_ratio : 1.0));
    };
  const auto known = faces(id);
  const auto best = std::max_element(
    known.begin(), known.end(),
    [&](const TagEstimate & a, const TagEstimate & b) {return score(a) < score(b);});
  if (best == known.end()) {return std::nullopt;}
  return *best;
}

std::vector<Place> Registry::places(const rover_explore::Grid * map)
{
  std::vector<Place> result;
  for (auto & [name, stored] : stored_) {
    const Pose2 pose = stored.anchor.correction(graph_).apply(stored.pose);
    result.push_back({name, pose, stored.source, 1, 0.0, std::nullopt, 0.0});
  }
  for (auto & [id, tag] : tags_) {
    const std::string & name = names_.at(id);
    const auto estimated = estimate(id);
    if (!estimated) {continue;}
    tag.face = estimated->normal;
    if (tag.kept && angle_between(*tag.kept, *tag.face) <= params_.cluster_angle) {
      tag.kept = tag.face;  // SLAM may have turned the map
    }
    std::optional<Pose2> current;
    if (tag.standing) {current = tag.standing_anchor.correction(graph_).apply(*tag.standing);}
    StandingParams standing = params_.standing;
    if (params_.squares.count(id) == 0) {standing.pile_room = 0.0;}
    const auto pose = map ?
      standing_pose(*map, estimated->tag, estimated->normal, standing, current) :
      std::nullopt;
    if (pose) {
      tag.standing = pose;
      tag.standing_anchor.attach(graph_, pose->point());
    } else if (!tag.standing) {
      continue;  // Nowhere known to be free yet.
    }
    if (stored_.count(name) != 0) {continue;}
    const auto stand = pose ? *pose : tag.standing_anchor.correction(graph_).apply(*tag.standing);
    Place place{name, stand, Source::kTag, static_cast<std::uint32_t>(estimated->count),
      rover_explore::distance(stand.point(), estimated->tag), std::nullopt, 0.0};
    for (const TagEstimate & face : faces(id)) {
      if (!map || angle_between(face.normal, estimated->normal) < 2.0) {continue;}
      if ((place.other = standing_pose(*map, face.tag, face.normal, standing))) {
        place.other_distance = rover_explore::distance(place.other->point(), face.tag);
      }
    }
    result.push_back(std::move(place));
  }
  return result;
}

std::optional<Pose2> Registry::dock(int id, const std::optional<Sighting> & now) const
{
  const auto found = tags_.find(id);
  const auto estimated = estimate(id);
  if (!estimated || !found->second.standing) {return std::nullopt;}
  // The other face of the sign has a plate of its own, but the robot is not going there.
  if (now && angle_between(now->normal, estimated->normal) > params_.cluster_angle) {
    return std::nullopt;
  }
  const Pose2 open =
    found->second.standing_anchor.correction(graph_).apply(*found->second.standing);
  return dock_pose(
    now ? now->tag : estimated->tag, estimated->normal, open.point(), params_.dock);
}

}  // namespace rover_places
