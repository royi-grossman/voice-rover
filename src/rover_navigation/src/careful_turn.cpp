// Nav2's rotation shim for a robot with corners among people: it turns on the spot before it follows
// a path. The shim asks the costmap whether the robot's footprint fits, and the costmap knows the legs
// of a person, not the body above them. So with anything closer than `turning_room` the controller
// behind it drives instead, as if there were no shim.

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
    lidar_.emplace(parent.lock(), name);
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
    if (lidar_->objection(clock_->now(), *tf_, costmap_ros_->getBaseFrameID()).empty()) {
      return RotationShimController::computeVelocityCommands(pose, velocity, goal_checker);
    }
    in_rotation_ = false;
    last_angular_vel_ = velocity.angular.z;
    return primary_controller_->computeVelocityCommands(pose, velocity, goal_checker);
  }

private:
  std::optional<LidarRoom> lidar_;
};

}  // namespace rover_navigation

PLUGINLIB_EXPORT_CLASS(rover_navigation::CarefulTurn, nav2_core::Controller)
