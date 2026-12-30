// Nav2's rotation shim for a robot with corners among people: it turns on the spot before it follows
// a path. The shim asks the costmap whether the robot's footprint fits, and the costmap knows the legs
// of a person, not the body above them. So with anything closer than `turning_room` the controller
// behind it drives instead, as if there were no shim.
//
// It also sets off slowly while somebody stands close: the collision monitor's slow zone ends at the
// robot's rear edge, and in a curve the rear corners swing towards whoever stands behind it. The camera
// does not see them there, so legs are told from tables and boxes by how narrow they are in the scan.

#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include "nav2_rotation_shim_controller/nav2_rotation_shim_controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rover_navigation/lidar_room.hpp"

namespace rover_navigation
{

class CarefulTurn : public nav2_rotation_shim_controller::RotationShimController
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    RotationShimController::configure(parent, name, tf, costmap);
    const auto node = parent.lock();
    lidar_.emplace(node, name);
    half_length_ = node->declare_parameter(name + ".half_length", 0.29);
    half_width_ = node->declare_parameter(name + ".half_width", 0.23);
    legs_within_ = node->declare_parameter(name + ".legs_within", 0.45);
    legs_speed_ = node->declare_parameter(name + ".legs_speed", 0.15);
  }

  void cleanup() override
  {
    lidar_.reset();
    RotationShimController::cleanup();
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    auto command = drive(pose, velocity, goal_checker);
    const double speed = std::abs(command.twist.linear.x);
    if (speed > legs_speed_ && lidar_->legs_near(
        clock_->now(), *tf_, costmap_ros_->getBaseFrameID(), half_length_, half_width_,
        legs_within_))
    {
      // The same curve, only slower.
      command.twist.linear.x *= legs_speed_ / speed;
      command.twist.angular.z *= legs_speed_ / speed;
    }
    return command;
  }

private:
  geometry_msgs::msg::TwistStamped drive(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker)
  {
    if (lidar_->objection(clock_->now(), *tf_, costmap_ros_->getBaseFrameID()).empty()) {
      return RotationShimController::computeVelocityCommands(pose, velocity, goal_checker);
    }
    in_rotation_ = false;
    last_angular_vel_ = velocity.angular.z;
    return primary_controller_->computeVelocityCommands(pose, velocity, goal_checker);
  }

  std::optional<LidarRoom> lidar_;
  double half_length_{0}, half_width_{0}, legs_within_{0}, legs_speed_{0};
};

}  // namespace rover_navigation

PLUGINLIB_EXPORT_CLASS(rover_navigation::CarefulTurn, nav2_core::Controller)
