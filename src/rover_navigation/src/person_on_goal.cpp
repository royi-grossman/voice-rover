// For the behavior tree: does somebody stand on the goal, and have they left?
//
// A person stops when the robot is right in front of them. A robot that waits there until its goal is
// free waits for ever, and so do they. So it stops while they still have room to walk on, or makes some.
// The camera's tracker hardly ever knows somebody who stands on the goal. The lidars see their legs.

#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/condition_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_behavior_tree/bt_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_navigation/answer_in_time.hpp"
#include "rover_navigation/person_on_goal.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/exceptions.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace rover_navigation
{

/// Reads the scans for all nodes of the tree, so that they agree on who stands there.
class GoalWatch
{
public:
  explicit GoalWatch(const BT::Blackboard::Ptr & blackboard)
  : node_(blackboard->get<rclcpp::Node::SharedPtr>("node")),
    tf_(blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer"))
  {
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    scans_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {waiting_ = std::move(scan);},
      options);
  }

  static std::shared_ptr<GoalWatch> shared(const BT::Blackboard::Ptr & blackboard)
  {
    std::shared_ptr<GoalWatch> watch;
    if (!blackboard->get("goal_watch", watch) || !watch) {
      watch = std::make_shared<GoalWatch>(blackboard);
      blackboard->set("goal_watch", watch);
    }
    return watch;
  }

  [[nodiscard]] double now() const {return node_->now().seconds();}
  [[nodiscard]] rclcpp::Logger logger() const {return node_->get_logger();}

  /// Whether somebody stands within `radius` of the goal.
  bool somebody_on(const geometry_msgs::msg::PoseStamped & goal, double radius)
  {
    executor_.spin_some();
    if (waiting_) {read(goal, radius);}
    return person_.there(now());
  }

  /// In the robot's frame, as of the last scan.
  [[nodiscard]] Point seen_from_robot(const Point & p) const
  {
    const double dx = p.x - robot_.x, dy = p.y - robot_.y;
    const double c = std::cos(robot_.yaw), s = std::sin(robot_.yaw);
    return {c * dx + s * dy, -s * dx + c * dy};
  }

  /// How far to drive out of the way of whoever stands there, see step_from().
  [[nodiscard]] double step(const Point & goal, double hold) const
  {
    constexpr double HALF_LENGTH = 0.29, HALF_WIDTH = 0.23, ENOUGH = 0.35;  // m
    if (!scan_ || !person_.at()) {return 0.0;}
    return step_from(
      seen_from_robot(*person_.at()), seen_from_robot(goal), hold, ENOUGH, [this](double ahead) {
        return room_at(
          scan_->ranges, scan_->angle_min, scan_->angle_increment, scan_->range_min, mount_, ahead,
          HALF_LENGTH, HALF_WIDTH);
      });
  }

  /// From the robot to whoever stands there.
  [[nodiscard]] double away() const
  {
    return person_.at() ? std::hypot(person_.at()->x - robot_.x, person_.at()->y - robot_.y) :
           std::numeric_limits<double>::infinity();
  }

  /// The way to a place where the robot does not hinder them, see place_aside(). Empty if none.
  [[nodiscard]] nav_msgs::msg::Path way_aside(const std::string & frame) const
  {
    constexpr double SPACING = 0.05;  // m
    nav_msgs::msg::Path path;
    path.header.frame_id = frame;
    path.header.stamp = node_->now();
    if (!person_.at()) {return path;}
    std::vector<Point> readings;
    readings.reserve(readings_.size());
    for (const auto & p : readings_) {readings.push_back(seen_from_robot(p));}
    const auto place = place_aside(seen_from_robot(*person_.at()), readings);
    if (!place) {return path;}
    const double far = std::hypot(place->x, place->y);
    const double yaw = robot_.yaw + std::atan2(place->y, place->x);
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.orientation.z = std::sin(yaw / 2);
    pose.pose.orientation.w = std::cos(yaw / 2);
    const int steps = std::max(1, static_cast<int>(std::ceil(far / SPACING)));
    for (int i = 0; i <= steps; ++i) {
      pose.pose.position.x = robot_.x + far * i / steps * std::cos(yaw);
      pose.pose.position.y = robot_.y + far * i / steps * std::sin(yaw);
      path.poses.push_back(pose);
    }
    return path;
  }

private:
  void read(const geometry_msgs::msg::PoseStamped & goal, double radius)
  {
    constexpr double WIDE = 0.25;  // m, the most a leg measures
    const auto & frame = waiting_->header.frame_id;
    try {
      const auto on_robot = tf_->lookupTransform("base_footprint", frame, tf2::TimePointZero);
      const auto on_map = tf_->lookupTransform(
        goal.header.frame_id, "base_footprint", tf2_ros::fromMsg(waiting_->header.stamp));
      mount_ = mount(on_robot);
      robot_ = mount(on_map);
    } catch (const tf2::TransformException &) {
      return;  // it is on its way: the scan is read at the next tick, or the one after it
    }
    scan_ = std::exchange(waiting_, nullptr);
    auto things = narrow_things(
      scan_->ranges, scan_->angle_min, scan_->angle_increment, scan_->range_min, mount_, WIDE);
    const double c = std::cos(robot_.yaw), s = std::sin(robot_.yaw);
    for (auto & thing : things) {
      for (auto & p : thing) {
        p = {robot_.x + c * p.x - s * p.y, robot_.y + s * p.x + c * p.y};
      }
    }
    readings_.clear();
    for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
      const double range = scan_->ranges[i];
      if (!std::isfinite(range) || range < scan_->range_min) {continue;}
      const double angle = mount_.yaw + scan_->angle_min + static_cast<double>(i) *
        scan_->angle_increment;
      const Point p{mount_.x + range * std::cos(angle), mount_.y + range * std::sin(angle)};
      readings_.push_back({robot_.x + c * p.x - s * p.y, robot_.y + s * p.x + c * p.y});
    }
    person_.see(
      things, readings_, {goal.pose.position.x, goal.pose.position.y}, radius,
      rclcpp::Time(scan_->header.stamp).seconds());
  }

  static Mount mount(const geometry_msgs::msg::TransformStamped & t)
  {
    const auto & at = t.transform.translation;
    return {at.x, at.y, tf2::getYaw(t.transform.rotation)};
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scans_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr waiting_, scan_;
  Mount mount_, robot_;
  std::vector<Point> readings_;  // of the last scan, in the frame of the goal
  PersonOnGoal person_;
};

/// Succeeds while somebody stands on the goal and the robot is so near that it has to care.
class IsSomebodyOnGoal : public BT::ConditionNode
{
public:
  IsSomebodyOnGoal(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::ConditionNode(name, conf), watch_(GoalWatch::shared(conf.blackboard)) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Where the robot is to go"),
      BT::InputPort<double>("radius", 0.65, "m round the goal in which somebody blocks it"),
      BT::InputPort<double>("within", 2.2, "m from the goal, farther off the robot drives on"),
      BT::InputPort<double>("hold", 1.8, "m from the goal where they have room to walk on"),
      BT::OutputPort<double>("step", "m to drive until there, straight on or back, 0 for none"),
      BT::OutputPort<double>("step_speed", "m/s, with the sign of the step")};
  }

  BT::NodeStatus tick() override
  {
    geometry_msgs::msg::PoseStamped goal;
    double radius = 0.65, within = 2.2, hold = 1.8;
    getInput("goal", goal);
    getInput("radius", radius);
    getInput("within", within);
    getInput("hold", hold);
    if (!watch_->somebody_on(goal, radius)) {return BT::NodeStatus::FAILURE;}
    const Point at{goal.pose.position.x, goal.pose.position.y};
    const Point from_here = watch_->seen_from_robot(at);
    if (std::hypot(from_here.x, from_here.y) > within) {return BT::NodeStatus::FAILURE;}
    const double step = watch_->step(at, hold);
    setOutput("step", step);
    setOutput("step_speed", std::copysign(0.15, step));
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<GoalWatch> watch_;
};

/// Succeeds if whoever stands on the goal has room to walk on. They do not while the robot is near.
class HasPersonRoom : public BT::ConditionNode
{
public:
  HasPersonRoom(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::ConditionNode(name, conf), watch_(GoalWatch::shared(conf.blackboard)) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Where the robot is to go"),
      BT::InputPort<double>("radius", 0.65, "m round the goal in which somebody blocks it"),
      BT::InputPort<double>("least", 1.1, "m from the robot to them")};
  }

  BT::NodeStatus tick() override
  {
    geometry_msgs::msg::PoseStamped goal;
    double radius = 0.65, least = 1.1;
    getInput("goal", goal);
    getInput("radius", radius);
    getInput("least", least);
    return !watch_->somebody_on(goal, radius) || watch_->away() >= least ?
           BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  std::shared_ptr<GoalWatch> watch_;
};

/// Finds the way to a place where the robot does not hinder them. Fails if there is none.
class FindWayAside : public BT::SyncActionNode
{
public:
  FindWayAside(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(name, conf), watch_(GoalWatch::shared(conf.blackboard)) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Where the robot is to go"),
      BT::OutputPort<nav_msgs::msg::Path>("path", "straight to a free place farther from them")};
  }

  BT::NodeStatus tick() override
  {
    geometry_msgs::msg::PoseStamped goal;
    getInput("goal", goal);
    const auto path = watch_->way_aside(goal.header.frame_id);
    if (path.poses.empty()) {
      RCLCPP_WARN(watch_->logger(), "in the way of somebody, and no free place to leave to");
      return BT::NodeStatus::FAILURE;
    }
    const auto & to = path.poses.back().pose.position;
    RCLCPP_INFO(
      watch_->logger(), "in the way of somebody %.2f m off, making room at (%.2f, %.2f)",
      watch_->away(), to.x, to.y);
    setOutput("path", path);
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<GoalWatch> watch_;
};

/// Waits until nobody stands on the goal any more, or until they have come so near that the robot is
/// in their way again. Fails when that takes too long.
class WaitUntilGoalIsFree : public BT::StatefulActionNode
{
public:
  WaitUntilGoalIsFree(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::StatefulActionNode(name, conf), watch_(GoalWatch::shared(conf.blackboard)) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Where the robot is to go"),
      BT::InputPort<double>("radius", 0.65, "m round the goal in which somebody blocks it"),
      BT::InputPort<double>("patience", 60.0, "s"),
      BT::InputPort<double>("least", 1.0, "m from the robot to them, nearer it is in the way")};
  }

  BT::NodeStatus onStart() override
  {
    since_ = watch_->now();
    RCLCPP_INFO(watch_->logger(), "somebody stands on the goal, waiting until they walk on");
    return onRunning();
  }

  BT::NodeStatus onRunning() override
  {
    geometry_msgs::msg::PoseStamped goal;
    double radius = 0.65, patience = 60.0, least = 1.0;
    getInput("goal", goal);
    getInput("radius", radius);
    getInput("patience", patience);
    getInput("least", least);
    const double waited = watch_->now() - since_;
    if (!watch_->somebody_on(goal, radius)) {
      RCLCPP_INFO(watch_->logger(), "the goal is free after %.1f s", waited);
      return BT::NodeStatus::SUCCESS;
    }
    if (watch_->away() < least) {
      RCLCPP_INFO(watch_->logger(), "they have come to %.2f m", watch_->away());
      return BT::NodeStatus::SUCCESS;
    }
    if (waited > patience) {
      RCLCPP_WARN(watch_->logger(), "somebody still stands on the goal after %.0f s", waited);
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override {}

private:
  std::shared_ptr<GoalWatch> watch_;
  double since_{0.0};
};

}  // namespace rover_navigation

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<rover_navigation::AnswerInTime>("AnswerInTime");
  factory.registerNodeType<rover_navigation::IsSomebodyOnGoal>("IsSomebodyOnGoal");
  factory.registerNodeType<rover_navigation::WaitUntilGoalIsFree>("WaitUntilGoalIsFree");
  factory.registerNodeType<rover_navigation::HasPersonRoom>("HasPersonRoom");
  factory.registerNodeType<rover_navigation::FindWayAside>("FindWayAside");
}
