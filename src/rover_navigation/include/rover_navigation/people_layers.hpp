// Two costmap layers that deal with people.
//
// PeopleLayer makes the way ahead of walking people expensive, so that the robot passes early and
// behind them. Where people are at the moment is the business of the range sensors' layers.
//
// FreshVoxelLayer is Nav2's voxel layer without the traces of people. The camera sees somebody walk up to
// the robot, but not the floor behind them, so every place they left stayed marked: a wall along their
// way, just where the robot should pass. The lidar looks all round. Where it sees through a place at
// which the camera saw something as high as the lidar, that something has gone.
#include <algorithm>
#include <array>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_costmap_2d/voxel_layer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rover_interfaces/msg/person_array.hpp"
#include "rover_navigation/lidar_view.hpp"
#include "rover_navigation/prediction.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rover_navigation
{

/// Everybody the tracker reports, where they are by now, in the frame of a costmap.
class TrackedPeople
{
public:
  TrackedPeople(
    rclcpp_lifecycle::LifecycleNode & node, const std::string & topic, tf2_ros::Buffer & tf,
    std::string frame, rclcpp::CallbackGroup::SharedPtr group)
  : tf_(tf), frame_(std::move(frame)), clock_(node.get_clock()), logger_(node.get_logger())
  {
    rclcpp::SubscriptionOptions options;
    options.callback_group = group;
    subscription_ = node.create_subscription<rover_interfaces::msg::PersonArray>(
      topic, 1,
      [this](rover_interfaces::msg::PersonArray::ConstSharedPtr message) {
        const std::lock_guard lock(mutex_);
        latest_ = message;
      },
      options);
  }

  std::vector<Walker> now()
  {
    rover_interfaces::msg::PersonArray::ConstSharedPtr people;
    {
      const std::lock_guard lock(mutex_);
      people = latest_;
    }
    if (!people || people->people.empty()) {
      return {};
    }
    const double age = (clock_->now() - people->header.stamp).seconds();
    if (std::abs(age) > MAX_AGE) {
      return {};
    }
    tf2::Transform to_costmap;
    try {
      // The latest transform: people are placed with centimetres of error, and map and odom drift
      // slowly against each other.
      tf2::fromMsg(
        tf_.lookupTransform(frame_, people->header.frame_id, tf2::TimePointZero).transform,
        to_costmap);
    } catch (const tf2::TransformException & problem) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 5000, "people not placed in the costmap: %s", problem.what());
      return {};
    }
    std::vector<Walker> walkers;
    for (const auto & person : people->people) {
      const auto & v = person.twist.twist.linear;
      const auto & p = person.pose.pose.position;
      const auto at = to_costmap * tf2::Vector3(p.x, p.y, 0.0);
      const auto walk = to_costmap.getBasis() * tf2::Vector3(v.x, v.y, 0.0);
      const double since = std::max(age, 0.0);
      walkers.push_back(
        {at.x() + walk.x() * since, at.y() + walk.y() * since, walk.x(), walk.y()});
    }
    return walkers;
  }

private:
  static constexpr double MAX_AGE = 1.0;  // s

  tf2_ros::Buffer & tf_;
  std::string frame_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_;
  std::mutex mutex_;
  rover_interfaces::msg::PersonArray::ConstSharedPtr latest_;
  rclcpp::Subscription<rover_interfaces::msg::PersonArray>::SharedPtr subscription_;
};

class PeopleLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("no node for the people layer");
    }
    const auto number = [&](const std::string & name, double value) {
        declareParameter(name, rclcpp::ParameterValue(value));
        return node->get_parameter(name_ + "." + name).as_double();
      };
    declareParameter("enabled", rclcpp::ParameterValue(false));
    enabled_ = node->get_parameter(name_ + ".enabled").as_bool();
    declareParameter("topic", rclcpp::ParameterValue(std::string("/people/tracks")));
    settings_.horizon = number("horizon", settings_.horizon);
    settings_.min_speed = number("min_speed", settings_.min_speed);
    settings_.width = number("width", settings_.width);
    settings_.widening = number("widening", settings_.widening);
    settings_.cost =
      std::clamp(number("cost", settings_.cost), 0.0, nav2_costmap_2d::MAX_NON_OBSTACLE * 1.0);
    settings_.fading = std::clamp(number("fading", settings_.fading), 0.0, 1.0);
    current_ = true;
    if (!enabled_) {
      return;
    }
    people_ = std::make_unique<TrackedPeople>(
      *node, node->get_parameter(name_ + ".topic").as_string(), *tf_,
      layered_costmap_->getGlobalFrameID(), callback_group_);
    RCLCPP_INFO(logger_, "expecting people where they walk to, %.1f s ahead", settings_.horizon);
  }

  void updateBounds(
    double, double, double, double * min_x, double * min_y, double * max_x,
    double * max_y) override
  {
    if (!enabled_) {
      return;
    }
    predictions_.clear();
    for (const auto & walker : people_->now()) {
      const Prediction prediction(walker, settings_);
      if (prediction.walks()) {
        predictions_.push_back(prediction);
      }
    }
    // What was painted the last time has to be taken away again.
    auto painted = std::move(painted_);
    painted_.clear();
    for (const auto & prediction : predictions_) {
      painted_.push_back(prediction.bounds());
      painted.push_back(painted_.back());
    }
    for (const auto & [x0, y0, x1, y1] : painted) {
      *min_x = std::min(*min_x, x0);
      *min_y = std::min(*min_y, y0);
      *max_x = std::max(*max_x, x1);
      *max_y = std::max(*max_y, y1);
    }
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i,
    int max_j) override
  {
    if (!enabled_) {
      return;
    }
    for (const auto & prediction : predictions_) {
      const auto [x0, y0, x1, y1] = prediction.bounds();
      int i0, j0, i1, j1;
      master.worldToMapEnforceBounds(x0, y0, i0, j0);
      master.worldToMapEnforceBounds(x1, y1, i1, j1);
      for (int j = std::max(j0, min_j); j < std::min(j1 + 1, max_j); ++j) {
        for (int i = std::max(i0, min_i); i < std::min(i1 + 1, max_i); ++i) {
          double x, y;
          master.mapToWorld(i, j, x, y);
          const auto before = master.getCost(i, j);
          const auto cost = prediction.cost(x, y);
          if (before != nav2_costmap_2d::NO_INFORMATION && cost > before) {
            master.setCost(i, j, cost);
          }
        }
      }
    }
  }

  void reset() override {}

  // Clearing the costmap is for obstacles that are not there. These costs renew themselves.
  bool isClearable() override {return false;}

private:
  PredictionSettings settings_;
  std::unique_ptr<TrackedPeople> people_;
  std::vector<Prediction> predictions_;
  std::vector<std::array<double, 4>> painted_;
};

class FreshVoxelLayer : public nav2_costmap_2d::VoxelLayer
{
public:
  void onInitialize() override
  {
    VoxelLayer::onInitialize();
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("no node for the voxel layer");
    }
    declareParameter("forget_traces", rclcpp::ParameterValue(false));
    declareParameter("scan_topic", rclcpp::ParameterValue(std::string("/scan")));
    if (!node->get_parameter(name_ + ".forget_traces").as_bool()) {
      return;
    }
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    subscription_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
      node->get_parameter(name_ + ".scan_topic").as_string(), rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
        const std::lock_guard lock(scan_mutex_);
        scan_ = scan;
      },
      options);
    RCLCPP_INFO(logger_, "forgetting what the lidar sees through");
  }

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    VoxelLayer::updateBounds(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
    const auto view = subscription_ ? look() : std::nullopt;
    if (!view) {
      return;
    }
    remember(*view);
    for (const auto & cell : marks_) {
      const auto & mark = cell.second;
      if (mark.through < TWICE) {
        continue;
      }
      // With it goes what was marked beside it at that time: a shoe is too low for the lidar. What was
      // there before stays: a pallet somebody walks past.
      for (int dj = -BESIDE; dj <= BESIDE; ++dj) {
        for (int di = -BESIDE; di <= BESIDE; ++di) {
          const auto beside = marks_.find({cell.first.first + di, cell.first.second + dj});
          if (beside != marks_.end() && beside->second.free &&
            std::abs(beside->second.since - mark.since) <= SAME_TIME)
          {
            forget(beside->second.index, min_x, min_y, max_x, max_y);
          }
        }
      }
    }
  }

  void reset() override
  {
    VoxelLayer::reset();
    marks_.clear();
  }

private:
  static constexpr double REACH = 4.0;       // m from the lidar: farther away its rays are too far apart
  static constexpr double MAX_AGE = 0.5;     // s, of a scan
  static constexpr double SAME_TIME = 1.5;   // s, longer than a foot stays on the floor
  static constexpr double BEHIND = 0.15;     // m the lidar has to see beyond a cell
  static constexpr int BESIDE = 4;           // cells
  static constexpr int TWICE = 2;            // updates in a row

  struct Mark
  {
    unsigned int index;
    double since;  // s
    bool free;     // for the lidar
    int through;   // updates in a row in which the lidar saw through something of its own height
  };

  struct View
  {
    LidarView lidar;
    uint32_t plane;  // bits of a voxel column just below, at and just above the lidar's height
    double time;
  };

  std::optional<View> look()
  {
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
    {
      const std::lock_guard lock(scan_mutex_);
      scan = scan_;
    }
    const auto node = node_.lock();
    if (!scan || !node) {
      return std::nullopt;
    }
    const double now = node->now().seconds();
    if (std::abs(now - rclcpp::Time(scan->header.stamp).seconds()) > MAX_AGE) {
      return std::nullopt;
    }
    geometry_msgs::msg::Transform pose;
    try {
      pose = tf_->lookupTransform(
        layered_costmap_->getGlobalFrameID(), scan->header.frame_id,
        tf2_ros::fromMsg(scan->header.stamp)).transform;
    } catch (const tf2::TransformException &) {
      return std::nullopt;  // it has not arrived yet: the next update will do
    }
    const int level = static_cast<int>((pose.translation.z - origin_z_) / z_resolution_);
    if (level < 1 || level + 1 >= size_z_) {
      return std::nullopt;
    }
    const LidarView lidar{pose.translation.x, pose.translation.y, tf2::getYaw(pose.rotation),
      scan->angle_min, scan->angle_increment, scan->range_min, scan->ranges};
    return View{lidar, 0x7u << (level - 1) << 16, now};
  }

  /// Brings marks_ up to date with the cells marked around the lidar
  void remember(const View & view)
  {
    std::map<std::pair<int, int>, Mark> marks;
    // Cells are remembered by their place in the world: the window moves with the robot.
    const int column = static_cast<int>(std::lround(origin_x_ / resolution_));
    const int row = static_cast<int>(std::lround(origin_y_ / resolution_));
    int i0, j0, i1, j1;
    worldToMapEnforceBounds(view.lidar.x - REACH, view.lidar.y - REACH, i0, j0);
    worldToMapEnforceBounds(view.lidar.x + REACH, view.lidar.y + REACH, i1, j1);
    for (int j = j0; j <= j1; ++j) {
      for (int i = i0; i <= i1; ++i) {
        const auto index = getIndex(i, j);
        if (costmap_[index] != nav2_costmap_2d::LETHAL_OBSTACLE) {
          continue;
        }
        double x, y;
        mapToWorld(i, j, x, y);
        const std::pair key(column + i, row + j);
        const auto known = marks_.find(key);
        Mark mark{index, view.time, view.lidar.sees_through(x, y, resolution_, BEHIND), 0};
        // Something there has to reach that height itself: a pallet beside a leg does not.
        if (mark.free && (voxel_grid_.getData()[index] & view.plane) &&
          (columns_around(i, j) & view.plane) == view.plane)
        {
          mark.through = 1;
        }
        if (known != marks_.end()) {
          mark.since = known->second.since;
          mark.through *= 1 + known->second.through;
        }
        marks.emplace(key, mark);
      }
    }
    marks_ = std::move(marks);
  }

  /// Everything marked in the columns of 3 x 3 cells: legs lean, and none fills a column alone.
  uint32_t columns_around(int i, int j)
  {
    uint32_t columns = 0;
    for (int y = std::max(j - 1, 0); y <= std::min<int>(j + 1, size_y_ - 1); ++y) {
      for (int x = std::max(i - 1, 0); x <= std::min<int>(i + 1, size_x_ - 1); ++x) {
        columns |= voxel_grid_.getData()[getIndex(x, y)];
      }
    }
    return columns;
  }

  void forget(unsigned int index, double * min_x, double * min_y, double * max_x, double * max_y)
  {
    costmap_[index] = nav2_costmap_2d::FREE_SPACE;
    voxel_grid_.clearVoxelColumn(index);
    unsigned int i, j;
    double x, y;
    indexToCells(index, i, j);
    mapToWorld(i, j, x, y);
    touch(x, y, min_x, min_y, max_x, max_y);
  }

  std::mutex scan_mutex_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
  std::map<std::pair<int, int>, Mark> marks_;
};

}  // namespace rover_navigation
