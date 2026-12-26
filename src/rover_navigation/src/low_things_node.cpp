// camera/points + scan -> low_things, see low_things.hpp. The costmaps take it as one more sensor.
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_navigation/low_things.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{

using rover_navigation::floor_between_rows;
using rover_navigation::LowThings;
using rover_navigation::LowThingsParams;
using rover_navigation::Point3;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;

class LowThingsNode : public rclcpp::Node
{
public:
  LowThingsNode()
  : Node("low_things"), params_(load_params()), things_(params_), buffer_(get_clock()),
    listener_(buffer_)
  {
    fixed_frame_ = declare_parameter("fixed_frame", "odom");
    base_frame_ = declare_parameter("base_frame", "base_footprint");
    period_ = declare_parameter("period", 0.2);
    max_range_ = declare_parameter("max_range", 2.5);
    publisher_ = create_publisher<PointCloud2>("low_things", rclcpp::SensorDataQoS());
    scans_ = create_subscription<LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](LaserScan::ConstSharedPtr scan) {scan_ = std::move(scan);});
    clouds_ = create_subscription<PointCloud2>(
      "camera/points", rclcpp::SensorDataQoS(), [this](const PointCloud2 & cloud) {look(cloud);});
  }

private:
  LowThingsParams load_params()
  {
    LowThingsParams p;
    p.max_height = declare_parameter("max_height", p.max_height);
    p.sightings = static_cast<int>(declare_parameter("sightings", p.sightings));
    p.range = declare_parameter("range", p.range);
    p.unseen = declare_parameter("unseen", p.unseen);
    return p;
  }

  [[nodiscard]] std::optional<tf2::Transform> lookup(
    const std::string & frame, const builtin_interfaces::msg::Time & stamp)
  {
    try {
      tf2::Transform result;
      // The newest pose if the one for this picture has not arrived yet.
      const bool known = buffer_.canTransform(fixed_frame_, frame, tf2_ros::fromMsg(stamp));
      tf2::fromMsg(
        buffer_.lookupTransform(
          fixed_frame_, frame, known ? tf2_ros::fromMsg(stamp) : tf2::TimePointZero).transform,
        result);
      return result;
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  void look(const PointCloud2 & cloud)
  {
    const double time = rclcpp::Time(cloud.header.stamp).seconds();
    if (time >= last_ && time - last_ < period_) {return;}
    const auto camera = lookup(cloud.header.frame_id, cloud.header.stamp);
    const auto base = lookup(base_frame_, cloud.header.stamp);
    // Without the lidar nobody can tell a pallet from the feet of a passer-by.
    if (!camera || !base || !scan_) {return;}
    const auto lidar = lookup(scan_->header.frame_id, scan_->header.stamp);
    if (!lidar) {return;}
    last_ = time;

    constexpr double kNothing = std::numeric_limits<double>::quiet_NaN();
    std::vector<Point3> seen;
    seen.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
      const tf2::Vector3 p(*x, *y, *z);
      if (!std::isfinite(p.length2()) || p.length() > max_range_) {
        seen.push_back({kNothing, kNothing, kNothing});
        continue;
      }
      const tf2::Vector3 q = *camera * p;
      seen.push_back({q.x(), q.y(), q.z()});
    }
    const auto between = floor_between_rows(seen, cloud.width, params_);
    seen.insert(seen.end(), between.begin(), between.end());
    std::vector<Point3> beams;
    for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
      const double range = scan_->ranges[i];
      if (!std::isfinite(range) || range < scan_->range_min) {continue;}
      const double angle = scan_->angle_min + static_cast<double>(i) * scan_->angle_increment;
      const tf2::Vector3 q =
        *lidar * tf2::Vector3(range * std::cos(angle), range * std::sin(angle), 0.0);
      beams.push_back({q.x(), q.y(), q.z()});
    }
    things_.update(time, seen, beams, base->getOrigin().x(), base->getOrigin().y());
    publish(cloud.header.stamp, *base);
  }

  /// In the robot's frame: a costmap measures the distance to a point from the cloud's origin.
  void publish(const builtin_interfaces::msg::Time & stamp, const tf2::Transform & base)
  {
    const auto points = things_.points();
    PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = base_frame_;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    const tf2::Transform to_base = base.inverse();
    for (const Point3 & p : points) {
      const tf2::Vector3 q = to_base * tf2::Vector3(p.x, p.y, p.z);
      *x = static_cast<float>(q.x());
      *y = static_cast<float>(q.y());
      *z = kHeight;
      ++x, ++y, ++z;
    }
    publisher_->publish(cloud);
  }

  static constexpr float kHeight = 0.1F;  // m above the floor, within what the costmaps mark

  LowThingsParams params_;
  LowThings things_;
  std::string fixed_frame_;
  std::string base_frame_;
  double period_{0.2};
  double max_range_{2.5};
  double last_{0.0};
  LaserScan::ConstSharedPtr scan_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  rclcpp::Publisher<PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<LaserScan>::SharedPtr scans_;
  rclcpp::Subscription<PointCloud2>::SharedPtr clouds_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LowThingsNode>());
  rclcpp::shutdown();
  return 0;
}
