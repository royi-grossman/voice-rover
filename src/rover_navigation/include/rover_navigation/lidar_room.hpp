// The last lidar scan, asked whether the robot has room to turn on the spot.
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rover_navigation/turning_room.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/exceptions.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace rover_navigation
{

class LidarRoom
{
public:
  /// Parameters turning_room, min_points and scan_timeout under `name`.
  template<typename NodeT>
  LidarRoom(const NodeT & node, const std::string & name)
  : room_(node->declare_parameter(name + ".turning_room", 0.55)),
    min_points_(node->declare_parameter(name + ".min_points", int64_t {3})),
    timeout_(node->declare_parameter(name + ".scan_timeout", 1.0))
  {
    scans_ = node->template create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
        const std::lock_guard lock(mutex_);
        scan_ = std::move(scan);
      });
  }

  /// Why the robot must not turn, empty if it may. Without a scan it does not turn blindly.
  [[nodiscard]] std::string objection(
    const rclcpp::Time & now, const tf2_ros::Buffer & tf, const std::string & base_frame)
  {
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
    {
      const std::lock_guard lock(mutex_);
      scan = scan_;
    }
    if (!scan || (now - scan->header.stamp).seconds() > timeout_) {return "no lidar scan";}
    Mount mount;
    try {
      const auto pose =
        tf.lookupTransform(base_frame, scan->header.frame_id, tf2::TimePointZero).transform;
      mount = {pose.translation.x, pose.translation.y, tf2::getYaw(pose.rotation)};
    } catch (const tf2::TransformException & e) {
      return e.what();
    }
    if (crowded(
        scan->ranges, scan->angle_min, scan->angle_increment, scan->range_min, mount, room_,
        static_cast<int>(min_points_)))
    {
      return "something is within the turning circle";
    }
    return {};
  }

private:
  double room_;
  int64_t min_points_;
  double timeout_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scans_;
  std::mutex mutex_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
};

}  // namespace rover_navigation
