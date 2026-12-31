// One saved map from the pose graphs of several robots.
//
//     join_graphs FOLDER
//
// The grids of two robots only lie on each other as well as one shift can bring them. To keep, their
// scans go into one pose graph: those of the first robot as they are, those of the others one after
// the other, matched against what is already there, as SLAM does it with the scans of a robot that
// comes back. FOLDER/join.yaml names the graphs, their shifts onto the first map and their places;
// the files of a map (rover_maps) are written to FOLDER.
//
// When all scans have found their places, most of them have done their work. slam_toolbox draws the
// whole map anew from all its scans every second, and as long as it does, the robot does not learn
// where it is. So only one scan is kept every kApart, see DESIGN.md.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "karto_sdk/Mapper.h"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rover_fleet_map/relation.hpp"
#include "yaml-cpp/yaml.h"

namespace
{

using rover_fleet_map::Pose2;

constexpr double kResolution = 0.05;
constexpr double kApart = 0.5;  ///< m, between the scans that are kept
constexpr double kLinked = 1.5;  ///< m, up to here two of them hold on to each other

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
