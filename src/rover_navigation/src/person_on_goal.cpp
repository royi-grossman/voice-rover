// Asks for the behavior tree whether the robot sees somebody standing on its goal.
//
// To the free place nearest to a blocked goal the robot drives up to half a metre from what stands
// there. Before a box that is right. Beside a person it once went past at 0.15 m and turned there.

#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/condition_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_behavior_tree/bt_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_navigation/person_at.hpp"

namespace rover_navigation
{

class PersonOnGoal : public BT::ConditionNode
{
public:
  PersonOnGoal(const std::string & name, const BT::NodeConfiguration & conf)
  : BT::ConditionNode(name, conf),
    node_(conf.blackboard->get<rclcpp::Node::SharedPtr>("node"))
  {
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    people_ = node_->create_subscription<rover_interfaces::msg::PersonArray>(
      "people/tracks", rclcpp::QoS(5),
      [this](rover_interfaces::msg::PersonArray::ConstSharedPtr msg) {last_ = msg;}, options);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Where the robot is to go"),
      BT::InputPort<double>("radius", 0.8, "m around the goal"),
      BT::InputPort<double>("forget", 2.0, "s, how long somebody counts who is not seen any more")};
  }

  BT::NodeStatus tick() override
  {
    executor_.spin_some();
    geometry_msgs::msg::PoseStamped goal;
    double radius = 0.8, forget = 2.0;
    getInput("goal", goal);
    getInput("radius", radius);
    getInput("forget", forget);
    // Both are in the map's frame. Old news, from before the camera or the tracker stopped, is none.
    const bool there = last_ && last_->header.frame_id == goal.header.frame_id &&
      (node_->now() - last_->header.stamp).seconds() <= forget &&
      person_at(*last_, goal.pose.position.x, goal.pose.position.y, radius, forget);
    if (there) {
      RCLCPP_INFO(node_->get_logger(), "somebody stands on the goal, the robot goes no nearer");
    }
    return there ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<rover_interfaces::msg::PersonArray>::SharedPtr people_;
  rover_interfaces::msg::PersonArray::ConstSharedPtr last_;
};

}  // namespace rover_navigation

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<rover_navigation::PersonOnGoal>("PersonOnGoal");
}
