// Nav2's spin for a robot with corners among people.
//
// Nav2 asks its costmap, which is up to half a second old and knows the legs of a person, not the
// body above them. This one asks the last lidar scan as well, before and during the turn, and gives
// up when anything is closer than `turning_room`. The behaviour tree then waits instead.

#include <memory>
#include <mutex>

#include "nav2_behaviors/plugins/spin.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_navigation/turning_room.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/exceptions.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace rover_navigation
{

class CarefulSpin : public nav2_behaviors::Spin
{
public:
  void onConfigure() override
  {
    Spin::onConfigure();
    const auto node = node_.lock();
    room_ = node->declare_parameter(behavior_name_ + ".turning_room", room_);
    min_points_ = node->declare_parameter(behavior_name_ + ".min_points", min_points_);
    timeout_ = node->declare_parameter(behavior_name_ + ".scan_timeout", timeout_);
    scans_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
        const std::lock_guard lock(mutex_);
        scan_ = std::move(scan);
      });
  }

  void onCleanup() override
  {
    scans_.reset();
    Spin::onCleanup();
  }

  nav2_behaviors::ResultStatus onRun(
    const std::shared_ptr<const SpinActionGoal> command) override
  {
    return room_to_turn() ? Spin::onRun(command) : refusal();
  }

  nav2_behaviors::ResultStatus onCycleUpdate() override
  {
    if (room_to_turn()) {return Spin::onCycleUpdate();}
    stopRobot();
    return refusal();
  }

private:
  [[nodiscard]] static nav2_behaviors::ResultStatus refusal()
  {
    return {nav2_behaviors::Status::FAILED, SpinActionResult::COLLISION_AHEAD};
  }

  /// False as well when the lidar is silent: the robot does not turn blindly.
  [[nodiscard]] bool room_to_turn()
  {
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
    {
      const std::lock_guard lock(mutex_);
      scan = scan_;
    }
    if (!scan || (clock_->now() - scan->header.stamp).seconds() > timeout_) {
      RCLCPP_WARN(logger_, "Not turning: no lidar scan");
      return false;
    }
    Mount mount;
    try {
      const auto pose = tf_->lookupTransform(
        robot_base_frame_, scan->header.frame_id, tf2::TimePointZero).transform;
      mount = {pose.translation.x, pose.translation.y, tf2::getYaw(pose.rotation)};
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(logger_, "Not turning: %s", e.what());
      return false;
    }
    if (crowded(
        scan->ranges, scan->angle_min, scan->angle_increment, scan->range_min, mount, room_,
        static_cast<int>(min_points_)))
    {
      RCLCPP_WARN(logger_, "Not turning: something is closer than %.2f m", room_);
      return false;
    }
    return true;
  }

  double room_{0.55};
  int64_t min_points_{3};
  double timeout_{1.0};
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scans_;
  std::mutex mutex_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
};

}  // namespace rover_navigation

PLUGINLIB_EXPORT_CLASS(rover_navigation::CarefulSpin, nav2_core::Behavior)
