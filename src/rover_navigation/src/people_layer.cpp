// A costmap layer that makes the way ahead of walking people expensive, so that the robot passes
// early and behind them. Where people are at the moment is the business of the range sensors' layers.
#include <algorithm>
#include <mutex>
#include <string>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_interfaces/msg/person_array.hpp"
#include "rover_navigation/prediction.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rover_navigation
{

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
    max_age_ = number("max_age", 1.0);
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
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    people_ = node->create_subscription<rover_interfaces::msg::PersonArray>(
      node->get_parameter(name_ + ".topic").as_string(), 1,
      [this](rover_interfaces::msg::PersonArray::ConstSharedPtr message) {
        const std::lock_guard lock(mutex_);
        latest_ = message;
      },
      options);
    RCLCPP_INFO(logger_, "expecting people where they walk to, %.1f s ahead", settings_.horizon);
  }

  void updateBounds(
    double, double, double, double * min_x, double * min_y, double * max_x,
    double * max_y) override
  {
    if (!enabled_) {
      return;
    }
    predictions_ = predict();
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

  void reset() override
  {
    const std::lock_guard lock(mutex_);
    latest_.reset();
  }

  // Clearing the costmap is for obstacles that are not there. These costs renew themselves.
  bool isClearable() override {return false;}

private:
  std::vector<Prediction> predict()
  {
    rover_interfaces::msg::PersonArray::ConstSharedPtr people;
    {
      const std::lock_guard lock(mutex_);
      people = latest_;
    }
    if (!people || people->people.empty()) {
      return {};
    }
    const auto node = node_.lock();
    const double age = (node->now() - people->header.stamp).seconds();
    if (age < -max_age_ || age > max_age_) {
      return {};
    }
    tf2::Transform to_costmap;
    try {
      // The latest transform: people are placed with centimetres of error, map and odom drift slowly.
      tf2::fromMsg(
        tf_->lookupTransform(
          layered_costmap_->getGlobalFrameID(), people->header.frame_id,
          tf2::TimePointZero).transform, to_costmap);
    } catch (const tf2::TransformException & problem) {
      RCLCPP_WARN_THROTTLE(
        logger_, *node->get_clock(), 5000, "people not placed in the costmap: %s", problem.what());
      return {};
    }
    std::vector<Prediction> predictions;
    for (const auto & person : people->people) {
      const auto & v = person.twist.twist.linear;
      const auto & p = person.pose.pose.position;
      const auto at = to_costmap * tf2::Vector3(p.x, p.y, 0.0);
      const auto walk = to_costmap.getBasis() * tf2::Vector3(v.x, v.y, 0.0);
      const Prediction prediction(
        {at.x() + walk.x() * std::max(age, 0.0), at.y() + walk.y() * std::max(age, 0.0), walk.x(),
          walk.y()}, settings_);
      if (prediction.walks()) {
        predictions.push_back(prediction);
      }
    }
    return predictions;
  }

  PredictionSettings settings_;
  double max_age_{1.0};
  std::mutex mutex_;
  rover_interfaces::msg::PersonArray::ConstSharedPtr latest_;
  rclcpp::Subscription<rover_interfaces::msg::PersonArray>::SharedPtr people_;
  std::vector<Prediction> predictions_;
  std::vector<std::array<double, 4>> painted_;
};

}  // namespace rover_navigation

PLUGINLIB_EXPORT_CLASS(rover_navigation::PeopleLayer, nav2_costmap_2d::Layer)
