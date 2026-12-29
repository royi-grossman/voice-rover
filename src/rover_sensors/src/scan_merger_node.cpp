// lidar_front/scan + lidar_rear/scan -> scan, as if one lidar stood in the middle of the robot.
//
// Only both together make a scan. With one of them silent there is none: half a view that looks like
// a whole one would let the robot drive into what the other lidar should have seen.
//
// Also lidar_front/points and lidar_rear/points: where the beams of each end, for Nav2. An obstacle
// layer of Nav2 that listens to laser scans of different shapes crashes, see nav2.yaml.
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_sensors/beam_ends.hpp"
#include "rover_sensors/own_body.hpp"
#include "rover_sensors/scan_merger.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/time.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "urdf/model.h"

namespace
{

using sensor_msgs::msg::LaserScan;

class ScanMergerNode : public rclcpp::Node
{
public:
  ScanMergerNode()
  : Node("scan_merger"), frame_(declare_parameter("frame", "lidar_link")),
    apart_(declare_parameter("apart", 0.03)), padding_(declare_parameter("padding", 0.03)),
    range_max_(declare_parameter("range_max", 12.0)),
    merger_(static_cast<std::size_t>(declare_parameter("beams", 540)), range_max_),
    buffer_(get_clock()), listener_(buffer_, this)
  {
    publisher_ = create_publisher<LaserScan>("scan", rclcpp::SensorDataQoS());
    description_ = create_subscription<std_msgs::msg::String>(
      "robot_description", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::String & msg) {
        urdf::Model model;
        if (model.initString(msg.data)) {
          arm_ = rover_sensors::solids(model, "base_footprint", padding_, true);
        }
      });
    const auto listen = [this](const std::string & lidar, std::size_t which) {
        ends_[which] = create_publisher<sensor_msgs::msg::PointCloud2>(
          lidar + "/points", rclcpp::SensorDataQoS());
        return create_subscription<LaserScan>(
          lidar + "/scan", rclcpp::SensorDataQoS(), [this, which](LaserScan::ConstSharedPtr scan) {
            ends_[which]->publish(rover_sensors::beam_ends(*scan));
            newest_[which] = std::move(scan);
            pair();
          });
      };
    scans_ = {listen("lidar_front", 0), listen("lidar_rear", 1)};
  }

private:
  void pair()
  {
    if (!newest_[0] || !newest_[1]) {return;}
    const rclcpp::Time first(newest_[0]->header.stamp), second(newest_[1]->header.stamp);
    if (std::abs((first - second).seconds()) > apart_) {return;}
    std::vector<rover_sensors::Scan> scans;
    for (const auto & scan : newest_) {
      auto part = prepare(*scan);
      if (!part) {return;}
      scans.push_back(std::move(*part));
    }
    LaserScan merged;
    merged.header.stamp = first < second ? second : first;
    merged.header.frame_id = frame_;
    merged.ranges = merger_.merge(scans);
    merged.angle_increment = static_cast<float>(merger_.step());
    merged.angle_min = static_cast<float>(-std::numbers::pi);
    merged.angle_max = static_cast<float>(std::numbers::pi - merger_.step());
    merged.scan_time = 0.1F;
    merged.range_min = 0.1F;
    merged.range_max = static_cast<float>(range_max_);
    publisher_->publish(merged);
    newest_ = {};
  }

  /// The scan with its lidar's place, without what the lidar sees of the arm.
  std::optional<rover_sensors::Scan> prepare(const LaserScan & scan)
  {
    const auto place = lookup(frame_, scan.header.frame_id, tf2::TimePointZero);
    if (!place) {return std::nullopt;}
    rover_sensors::Scan part{
      place->getOrigin().x(), place->getOrigin().y(), tf2::getYaw(place->getRotation()),
      scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max, scan.ranges};
    const auto stamp = tf2_ros::fromMsg(scan.header.stamp);
    const auto carrier = [&](const std::string & link) {
        const auto then = lookup(scan.header.frame_id, link, stamp);
        return then ? then : lookup(scan.header.frame_id, link, tf2::TimePointZero);
      };
    if (arm_.empty() || !own_.place(arm_, carrier)) {return part;}
    for (std::size_t i = 0; i < part.ranges.size(); ++i) {
      const double angle = part.angle_min + static_cast<double>(i) * part.step;
      const float range = part.ranges[i];
      if (std::isfinite(range) && range < 1.5F && own_.holds(
          range * static_cast<float>(std::cos(angle)), range * static_cast<float>(std::sin(angle)),
          0.0F))
      {
        part.ranges[i] = std::numeric_limits<float>::quiet_NaN();
      }
    }
    return part;
  }

  std::optional<tf2::Transform> lookup(
    const std::string & to, const std::string & from, const tf2::TimePoint & time)
  {
    try {
      tf2::Transform result;
      tf2::fromMsg(buffer_.lookupTransform(to, from, time).transform, result);
      return result;
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  std::string frame_;
  double apart_;    ///< s, the most between the two scans of a pair
  double padding_;  ///< m around the arm
  double range_max_;
  rover_sensors::ScanMerger merger_;
  std::vector<rover_sensors::Solid> arm_;
  rover_sensors::OwnBody own_;
  std::array<LaserScan::ConstSharedPtr, 2> newest_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  rclcpp::Publisher<LaserScan>::SharedPtr publisher_;
  std::array<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr, 2> ends_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_;
  std::array<rclcpp::Subscription<LaserScan>::SharedPtr, 2> scans_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanMergerNode>());
  rclcpp::shutdown();
  return 0;
}
