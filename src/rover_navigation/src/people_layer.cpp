// Two costmap layers that know the tracked people.
//
// PeopleLayer makes the way ahead of walking people expensive, so that the robot passes early and
// behind them. Where people are at the moment is the business of the range sensors' layers.
//
// PeopleVoxelLayer is Nav2's voxel layer without the traces of people. The camera sees somebody walk
// up to the robot, but not the floor behind them, so every place they left stayed marked: a wall along
// their way, just where the robot should pass. The lidar marks people too, and it looks all round and
// forgets them at once.
#include <algorithm>
#include <array>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_costmap_2d/voxel_layer.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rover_interfaces/msg/person_array.hpp"
#include "rover_navigation/prediction.hpp"
#include "tf2/LinearMath/Transform.h"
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

class PeopleVoxelLayer : public nav2_costmap_2d::VoxelLayer
{
public:
  void onInitialize() override
  {
    VoxelLayer::onInitialize();
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("no node for the voxel layer");
    }
    declareParameter("forget_people", rclcpp::ParameterValue(false));
    declareParameter("people_topic", rclcpp::ParameterValue(std::string("/people/tracks")));
    declareParameter("person_radius", rclcpp::ParameterValue(0.5));
    person_radius_ = node->get_parameter(name_ + ".person_radius").as_double();
    if (node->get_parameter(name_ + ".forget_people").as_bool()) {
      people_ = std::make_unique<TrackedPeople>(
        *node, node->get_parameter(name_ + ".people_topic").as_string(), *tf_,
        layered_costmap_->getGlobalFrameID(), callback_group_);
      RCLCPP_INFO(logger_, "leaving people to the lidar");
    }
  }

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    if (!people_) {
      VoxelLayer::updateBounds(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
      return;
    }
    // The window moves first, as it would in there, so that cells keep their index.
    if (layered_costmap_->isRolling()) {
      updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
    }
    const auto before = around(people_->now());
    VoxelLayer::updateBounds(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
    // What was marked before somebody came is more than a person and stays: a pallet they walk past.
    for (const auto & cell : before) {
      if (costmap_[cell.index] == nav2_costmap_2d::LETHAL_OBSTACLE) {
        costmap_[cell.index] = cell.cost;
        voxel_grid_.getData()[cell.index] = cell.column;
      }
    }
  }

private:
  struct Cell
  {
    unsigned int index;
    uint32_t column;
    unsigned char cost;
  };

  /// Every cell near a person that is not marked yet
  std::vector<Cell> around(const std::vector<Walker> & people)
  {
    std::vector<Cell> cells;
    for (const auto & person : people) {
      int i0, j0, i1, j1;
      worldToMapEnforceBounds(person.x - person_radius_, person.y - person_radius_, i0, j0);
      worldToMapEnforceBounds(person.x + person_radius_, person.y + person_radius_, i1, j1);
      for (int j = j0; j <= j1; ++j) {
        for (int i = i0; i <= i1; ++i) {
          double x, y;
          mapToWorld(i, j, x, y);
          const auto index = getIndex(i, j);
          if (costmap_[index] != nav2_costmap_2d::LETHAL_OBSTACLE &&
            std::hypot(x - person.x, y - person.y) <= person_radius_)
          {
            cells.push_back({index, voxel_grid_.getData()[index], costmap_[index]});
          }
        }
      }
    }
    return cells;
  }

  double person_radius_{0.5};
  std::unique_ptr<TrackedPeople> people_;
};

}  // namespace rover_navigation

PLUGINLIB_EXPORT_CLASS(rover_navigation::PeopleLayer, nav2_costmap_2d::Layer)
PLUGINLIB_EXPORT_CLASS(rover_navigation::PeopleVoxelLayer, nav2_costmap_2d::Layer)
