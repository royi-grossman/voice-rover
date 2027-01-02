// One saved map from the pose graphs of several robots.
//
//     join_graphs FOLDER
//
// The grids of two robots only lie on each other as well as one shift can bring them. To keep, their
// scans go into one pose graph: those of the first robot as they are, those of the others one after
// the other, matched against what is already there, as SLAM does it with the scans of a robot that
// comes back. FOLDER/join.yaml names the graphs, their shifts onto the first map and their places;
// the files of a map (rover_maps) are written to FOLDER, and the grid of each robot's own map into a
// folder named like its graph.
//
// When all scans have found their places, most of them have done their work. slam_toolbox draws the
// whole map anew from all its scans every second, and as long as it does, the robot does not learn
// where it is. So only one scan is kept every kApart, see DESIGN.md.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "karto_sdk/Mapper.h"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rover_fleet_map/match.hpp"
#include "rover_fleet_map/relation.hpp"
#include "yaml-cpp/yaml.h"

namespace
{

using rover_fleet_map::Pose2;

constexpr double kResolution = 0.05;
constexpr double kApart = 0.5;  ///< m, between the scans that are kept
constexpr double kLinked = 1.5;  ///< m, up to here two of them hold on to each other
constexpr double kSquare = 0.5;  ///< m
constexpr double kAlike = 0.5;  ///< Share of the squares two scans have to have in common.
constexpr double kVisit = 20.0;  ///< m of way; two scans further apart are of two visits
constexpr double kFit = 0.6;  ///< Share of the points of a scan that have to lie on a wall.
constexpr double kReach = 0.4;  ///< m, how far off a scan may be; less in every round
constexpr int kRounds = 5;
constexpr double kView = 8.0;  ///< m around the start; scans from there see what the first one saw
constexpr double kStill = 0.01;  ///< m, less than this and nothing has moved

struct Named
{
  std::string name;
  Pose2 pose;
  int observations{0};
  karto::LocalizedRangeScan * scan{nullptr};  ///< The nearest one. The pose is as seen from there.
};

/// A scan before and after: whatever was measured near it moves with it.
struct Moved
{
  Pose2 before;
  karto::LocalizedRangeScan * scan;
};

Pose2 from(const karto::Pose2 & p) {return {p.GetX(), p.GetY(), p.GetHeading()};}
karto::Pose2 to(const Pose2 & p) {return {p.x, p.y, p.yaw};}

std::vector<karto::LocalizedRangeScan *> in_order(karto::Mapper & mapper)
{
  auto scans = mapper.GetAllProcessedScans();
  scans.erase(std::remove(scans.begin(), scans.end(), nullptr), scans.end());
  std::sort(
    scans.begin(), scans.end(),
    [](const auto * a, const auto * b) {return a->GetUniqueId() < b->GetUniqueId();});
  return scans;
}

std::unique_ptr<karto::OccupancyGrid> draw(karto::Mapper & mapper)
{
  return std::unique_ptr<karto::OccupancyGrid>(
    karto::OccupancyGrid::CreateFromScans(mapper.GetAllProcessedScans(), kResolution, 2, 0.1));
}

void write_grid(karto::Mapper & mapper, const std::string & folder)
{
  std::filesystem::create_directories(folder);
  const auto grid = draw(mapper);
  const int width = grid->GetWidth();
  const int height = grid->GetHeight();
  std::ofstream image(folder + "/map.pgm", std::ios::binary);
  image << "P5\n" << width << " " << height << "\n255\n";
  for (int y = height - 1; y >= 0; --y) {
    for (int x = 0; x < width; ++x) {
      const auto value = grid->GetValue(karto::Vector2<kt_int32s>(x, y));
      const char level = value == karto::GridStates_Occupied ? '\0' :
        value == karto::GridStates_Free ? static_cast<char>(254) : static_cast<char>(205);
      image.put(level);
    }
  }
  const auto offset = grid->GetCoordinateConverter()->GetOffset();
  std::ofstream(folder + "/map.yaml") <<
    "image: map.pgm\nresolution: " << kResolution << "\norigin: [" << offset.GetX() << ", " <<
    offset.GetY() << ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n";
}

/// The readings of a scan without what is not on the map: people who walked by. Many scans see the
/// floor again after them, the few that are kept might not.
std::vector<kt_double> without_passers_by(
  const karto::LocalizedRangeScan & scan, const karto::OccupancyGrid & grid)
{
  constexpr int kNear = 2;  // cells
  auto readings = scan.GetRangeReadingsVector();
  const auto & points = scan.GetPointReadings();
  for (std::size_t i = 0; i < std::min(readings.size(), points.size()); ++i) {
    const auto cell = grid.WorldToGrid(points[i]);
    bool there = false;
    for (int y = -kNear; y <= kNear && !there; ++y) {
      for (int x = -kNear; x <= kNear && !there; ++x) {
        const karto::Vector2<kt_int32s> at(cell.GetX() + x, cell.GetY() + y);
        there = grid.IsValidGridIndex(at) && grid.GetValue(at) == karto::GridStates_Occupied;
      }
    }
    if (!there) {readings[i] = 0.0;}  // Karto passes over it
  }
  return readings;
}

using Scans = std::vector<karto::LocalizedRangeScan *>;

std::vector<rover_explore::Point> points(const karto::LocalizedRangeScan & scan)
{
  std::vector<rover_explore::Point> result;
  for (const auto & p : scan.GetPointReadings(true)) {
    result.push_back({p.GetX(), p.GetY()});
  }
  return result;
}

/// The squares of the hall in which a scan met something.
std::set<std::pair<int, int>> met(const karto::LocalizedRangeScan & scan)
{
  std::set<std::pair<int, int>> squares;
  for (const auto & p : points(scan)) {
    squares.emplace(
      static_cast<int>(std::floor(p.x / kSquare)), static_cast<int>(std::floor(p.y / kSquare)));
  }
  return squares;
}

/// One of the scans that are matched once more.
struct Look
{
  karto::LocalizedRangeScan * scan;
  std::size_t robot;
  double way;  ///< m, how far the robot had driven
  std::vector<rover_explore::Point> points;
  std::set<std::pair<int, int>> squares;
};

/// The way from one scan to the next, in m.
double driven(const karto::LocalizedRangeScan & a, const karto::LocalizedRangeScan & b)
{
  return rover_explore::distance(
    from(a.GetCorrectedPose()).point(), from(b.GetCorrectedPose()).point());
}

/// Of every robot a scan each kApart of its way.
std::vector<Look> looks(const std::vector<Scans> & robots)
{
  std::vector<Look> result;
  for (std::size_t robot = 0; robot < robots.size(); ++robot) {
    double way = 0.0;
    const karto::LocalizedRangeScan * last = nullptr;
    for (auto * scan : robots[robot]) {
      way += last ? driven(*last, *scan) : 0.0;
      last = scan;
      const bool same = !result.empty() && result.back().robot == robot;
      if (same && way - result.back().way < kApart) {continue;}
      result.push_back({scan, robot, way, points(*scan), met(*scan)});
    }
  }
  return result;
}

/// Whether the two were taken on one visit, so that SLAM has matched them itself.
bool one_visit(const Look & a, const Look & b)
{
  return a.robot == b.robot && std::abs(a.way - b.way) < kVisit;
}

using Link = karto::Edge<karto::LocalizedRangeScan>;

/// `look` against the other visit, of `robot`, that met most of what it met, or nothing.
Link * link(
  const Look & look, const std::vector<Look> & all, std::size_t robot, double reach,
  karto::Mapper & mapper)
{
  std::vector<std::pair<double, const Look *>> alike;
  for (const auto & other : all) {
    // Every pair once, the later one against the earlier one.
    if (other.robot != robot || &other >= &look || one_visit(look, other)) {continue;}
    const auto both = std::count_if(
      look.squares.begin(), look.squares.end(),
      [&](const auto & square) {return other.squares.count(square) > 0;});
    const double share = static_cast<double>(both) / static_cast<double>(look.squares.size());
    if (share >= kAlike) {alike.emplace_back(share, &other);}
  }
  if (alike.empty()) {return nullptr;}
  std::sort(alike.rbegin(), alike.rend());
  const Look & best = *alike.front().second;
  std::vector<rover_explore::Point> cloud;
  for (const auto & [share, other] : alike) {
    if (std::abs(other->way - best.way) < kVisit / 2) {
      cloud.insert(cloud.end(), other->points.begin(), other->points.end());
    }
  }
  const auto found = rover_fleet_map::match(
    rover_fleet_map::walls(cloud), look.points, from(look.scan->GetCorrectedPose()),
    reach);
  if (!found || found->share < kFit) {return nullptr;}
  karto::Matrix3 covariance;
  for (int a = 0; a < 3; ++a) {
    for (int b = 0; b < 3; ++b) {
      covariance(a, b) = found->covariance.at(3 * a + b);
    }
  }
  const auto & vertices = mapper.GetGraph()->GetVertices().begin()->second;
  auto * result = new Link(
    vertices.at(best.scan->GetUniqueId()), vertices.at(look.scan->GetUniqueId()));
  result->SetLabel(
    new karto::LinkInfo(best.scan->GetCorrectedPose(), to(found->pose), covariance));
  return result;
}

/// Lets go of what SLAM, and adding the second robot, linked between two visits. Where a robot had
/// drifted before it came back, such a link holds a wall in the wrong place against those below.
/// What is left is how each robot drove.
void let_go(karto::Mapper & mapper, karto::ScanSolver & solver, const std::vector<Scans> & robots)
{
  std::map<const karto::LocalizedRangeScan *, Look> seen;
  for (std::size_t robot = 0; robot < robots.size(); ++robot) {
    double way = 0.0;
    const karto::LocalizedRangeScan * last = nullptr;
    for (auto * scan : robots[robot]) {
      way += last ? driven(*last, *scan) : 0.0;
      last = scan;
      seen[scan] = {scan, robot, way, {}, {}};
    }
  }
  int count = 0;
  for (const auto * edge : mapper.GetGraph()->GetEdges()) {
    const auto * a = edge->GetSource()->GetObject();
    const auto * b = edge->GetTarget()->GetObject();
    if (one_visit(seen.at(a), seen.at(b))) {continue;}
    solver.RemoveConstraint(a->GetUniqueId(), b->GetUniqueId());
    ++count;
  }
  std::cout << "let go of " << count << " links between visits" << std::endl;
}

/// SLAM holds a scan only to those near it. So a wall that was seen on two visits, by two robots or
/// by one, and from different places, may be on the map twice. Here the scans of each visit are
/// matched against those of another one that met the same things, wherever they were taken, and all
/// of them find their places again, until nothing moves any more.
void settle(karto::Mapper & mapper, karto::ScanSolver & solver, const std::vector<Scans> & robots)
{
  let_go(mapper, solver, robots);
  std::vector<Link *> links;
  for (int round = 1; round <= kRounds; ++round) {
    const auto all = looks(robots);
    std::vector<Link *> found;
    for (const auto & look : all) {
      for (std::size_t robot = 0; robot <= look.robot; ++robot) {
        if (auto * one = link(look, all, robot, kReach / round, mapper)) {found.push_back(one);}
      }
    }
    for (const auto * link : links) {
      solver.RemoveConstraint(
        link->GetSource()->GetObject()->GetUniqueId(),
        link->GetTarget()->GetObject()->GetUniqueId());
    }
    links = found;
    for (auto * link : links) {
      solver.AddConstraint(link);
    }
    std::vector<rover_explore::Point> before;
    const auto scans = in_order(mapper);
    for (const auto * scan : scans) {
      before.push_back(from(scan->GetCorrectedPose()).point());
    }
    mapper.CorrectPoses();
    std::vector<double> moved;
    for (std::size_t i = 0; i < scans.size(); ++i) {
      moved.push_back(
        rover_explore::distance(before[i], from(scans[i]->GetCorrectedPose()).point()));
    }
    std::sort(moved.begin(), moved.end());
    const double most = moved.at(moved.size() * 95 / 100);
    std::cout << "round " << round << ": " << links.size() <<
      " links between visits, 95 % moved up to " <<
      most << " m, one " << moved.back() << " m" << std::endl;
    if (most < kStill) {break;}
  }
}

/// Lays the whole map on its first scan, as it is, without bending it. Only that scan is where the
/// robot was switched on for certain. The next ones are up to 0.2 degrees off, as SLAM turns a scan
/// in steps of 0.1, and the map hangs on them: 30 m away its walls are 0.1 m beside their place.
void lay_on_start(karto::Mapper & mapper, const karto::LocalizedRangeScan & first)
{
  const Pose2 start = from(first.GetCorrectedPose());
  const auto scans = in_order(mapper);
  std::vector<rover_explore::Point> cloud;
  for (const auto * scan : scans) {
    if (scan == &first || driven(*scan, first) > kView) {continue;}
    for (const auto & point : points(*scan)) {
      cloud.push_back(point);
    }
  }
  const auto seen = rover_fleet_map::match(rover_fleet_map::walls(cloud), points(first), start);
  if (!seen) {return;}
  // `seen` is where the map has the start. What brings that to `start` brings all the rest along.
  const double yaw = start.yaw - seen->pose.yaw;
  const Pose2 turned = rover_fleet_map::apply({0.0, 0.0, yaw}, seen->pose);
  const Pose2 shift{start.x - turned.x, start.y - turned.y, yaw};
  for (auto * scan : scans) {
    if (scan == &first) {continue;}
    scan->SetCorrectedPoseAndUpdate(
      to(rover_fleet_map::apply(shift, from(scan->GetCorrectedPose()))));
  }
  std::cout << "laid on the first scan: " << shift.x << " m, " << shift.y << " m, turned by " <<
    yaw << std::endl;
}

struct Graph
{
  karto::Mapper & mapper;
  karto::Dataset & dataset;
};

/// The same map from fewer scans: they stay where they are, and are linked anew as they stand.
Graph thinned(karto::Mapper & full, karto::Sensor * sensor)
{
  Graph thin{*new karto::Mapper, *new karto::Dataset};
  for (auto * parameter : full.GetParameterManager()->GetParameterVector()) {
    thin.mapper.GetParameterManager()->Get(parameter->GetName())->SetValueFromString(
      parameter->GetValueAsString());
  }
  thin.mapper.Initialize(
    dynamic_cast<karto::LaserRangeFinder *>(sensor)->GetRangeThreshold());
  thin.dataset.Add(sensor, true);
  auto * scans = thin.mapper.GetMapperSensorManager();
  scans->RegisterSensor(sensor->GetName());

  const auto all = in_order(full);
  const auto grid = draw(full);
  std::vector<rover_explore::Point> places;
  for (const auto * scan : all) {
    places.push_back(from(scan->GetCorrectedPose()).point());
  }
  // How sure a link is: 2 cm and 0.5 degrees.
  karto::Matrix3 covariance;
  covariance(0, 0) = covariance(1, 1) = 0.02 * 0.02;
  covariance(2, 2) = 0.0087 * 0.0087;
  std::vector<karto::LocalizedRangeScan *> kept;
  for (const std::size_t i : rover_fleet_map::spread(places, kApart)) {
    auto * scan = new karto::LocalizedRangeScan(
      sensor->GetName(), without_passers_by(*all[i], *grid));
    scan->SetOdometricPose(all[i]->GetOdometricPose());
    scan->SetCorrectedPose(all[i]->GetCorrectedPose());
    scan->SetTime(all[i]->GetTime());
    scans->AddScan(scan);
    thin.dataset.Add(scan);
    thin.mapper.GetGraph()->AddVertex(scan);
    const auto here = from(scan->GetCorrectedPose()).point();
    for (auto * other : kept) {
      const auto there = from(other->GetCorrectedPose()).point();
      if (other != kept.back() && rover_explore::distance(here, there) > kLinked) {continue;}
      kt_bool is_new = false;
      auto * edge = thin.mapper.GetGraph()->AddEdge(other, scan, is_new);
      edge->SetLabel(
        new karto::LinkInfo(other->GetCorrectedPose(), scan->GetCorrectedPose(), covariance));
    }
    scans->SetLastScan(scan);
    kept.push_back(scan);
  }
  return thin;
}

void run(const std::string & folder)
{
  const YAML::Node plan = YAML::LoadFile(folder + "/join.yaml");
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("join_graphs");
  node->declare_parameter("debug_logging", false);  // slam_toolbox does it, the solver asks for it
  pluginlib::ClassLoader<karto::ScanSolver> loader("slam_toolbox", "karto::ScanSolver");
  const auto solver = loader.createSharedInstance("solver_plugins::CeresSolver");
  solver->Configure(node);

  // Karto and its data sets each want to free the same scans, so nothing here is ever tidied up.
  auto & mapper = *new karto::Mapper;
  auto & dataset = *new karto::Dataset;
  std::map<std::string, Named> places;
  std::vector<Scans> robots;
  bool first = true;
  karto::Name laser;
  karto::Sensor * sensor = nullptr;
  for (const auto & robot : plan["robots"]) {
    const auto graph = robot["graph"].as<std::string>();
    const auto s = robot["shift"].as<std::vector<double>>();
    const Pose2 shift{s.at(0), s.at(1), s.at(2)};
    std::vector<Moved> moved;
    std::size_t refused = 0;
    if (first) {
      mapper.LoadFromFile(graph + ".posegraph");
      dataset.LoadFromFile(graph + ".data");
      for (const auto & [name, vertices] : mapper.GetGraph()->GetVertices()) {
        for (const auto & [id, vertex] : vertices) {
          if (vertex) {solver->AddNode(vertex);}
        }
      }
      for (auto * edge : mapper.GetGraph()->GetEdges()) {
        solver->AddConstraint(edge);
      }
      mapper.SetScanSolver(solver.get());
      sensor = dynamic_cast<karto::Sensor *>(dataset.GetLasers().at(0));
      karto::SensorManager::GetInstance()->RegisterSensor(sensor, true);
      laser = sensor->GetName();
      write_grid(mapper, graph);  // not before Karto knows the laser
      solver->Compute();
      for (auto * scan : in_order(mapper)) {
        moved.push_back({from(scan->GetCorrectedPose()), scan});
      }
      first = false;
    } else {
      auto & other = *new karto::Mapper;
      auto & data = *new karto::Dataset;
      other.LoadFromFile(graph + ".posegraph");
      data.LoadFromFile(graph + ".data");
      write_grid(other, graph);
      bool attached = false;
      for (const auto * old : in_order(other)) {
        const Pose2 before = from(old->GetCorrectedPose());
        const karto::Pose2 pose = to(rover_fleet_map::apply(shift, before));
        auto scan = std::make_unique<karto::LocalizedRangeScan>(
          laser, old->GetRangeReadingsVector());
        scan->SetOdometricPose(pose);
        scan->SetCorrectedPose(pose);
        scan->SetTime(old->GetTime());
        // The first one looks for its neighbours itself, the rest follow it.
        const bool taken = attached ?
          mapper.Process(scan.get()) : mapper.ProcessAgainstNodesNearBy(scan.get());
        if (!taken) {
          ++refused;
          continue;
        }
        attached = true;
        dataset.Add(scan.get());
        moved.push_back({before, scan.release()});
      }
    }
    robots.emplace_back();
    for (const auto & scan : moved) {
      robots.back().push_back(scan.scan);
    }
    std::cout << graph << ": " << moved.size() << " scans, " << refused << " left out" << std::endl;
    for (const auto & entry : robot["places"]) {
      const auto p = entry.second.as<std::vector<double>>();
      Named place{entry.first.as<std::string>(), {p.at(0), p.at(1), p.at(2)},
        p.size() > 3 ? static_cast<int>(p[3]) : 1, nullptr};
      const auto known = places.find(place.name);
      if (moved.empty() || (known != places.end() &&
        known->second.observations >= place.observations))
      {
        continue;
      }
      const auto near = std::min_element(
        moved.begin(), moved.end(), [&](const Moved & a, const Moved & b) {
          return rover_explore::distance(a.before.point(), place.pose.point()) <
                 rover_explore::distance(b.before.point(), place.pose.point());
        });
      place.pose = rover_fleet_map::apply(rover_fleet_map::inverse(near->before), place.pose);
      place.scan = near->scan;
      places[place.name] = place;
    }
  }
  mapper.CorrectPoses();
  settle(mapper, *solver, robots);
  lay_on_start(mapper, *robots.at(0).at(0));
  std::ofstream list(folder + "/places.yaml");
  for (const auto & [name, place] : places) {
    const Pose2 at = rover_fleet_map::apply(
      from(place.scan->GetCorrectedPose()), place.pose);
    list << name << ": [" << at.x << ", " << at.y << ", " << at.yaw << "]\n";
  }
  const Graph thin = thinned(mapper, sensor);
  write_grid(thin.mapper, folder);
  thin.mapper.SaveToFile(folder + "/graph.posegraph");
  thin.dataset.SaveToFile(folder + "/graph.data");
  std::cout << "joined " << in_order(mapper).size() << " scans, kept " <<
    in_order(thin.mapper).size() << ", " << places.size() << " places" << std::endl;
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  if (argc < 2) {
    std::cerr << "usage: join_graphs FOLDER" << std::endl;
    return 2;
  }
  try {
    run(argv[1]);
    std::_Exit(0);
  } catch (const std::exception & error) {
    std::cerr << "join_graphs: " << error.what() << std::endl;
    std::_Exit(1);
  }
}
