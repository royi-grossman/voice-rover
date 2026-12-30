// The points where the beams of a lidar end, as a point cloud in the lidar's own frame.
#pragma once

#include <cmath>
#include <cstddef>

#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace rover_sensors
{

/// A beam that met nothing ends just within the range of the lidar: up to there it is free. One
/// without a value has no point.
inline sensor_msgs::msg::PointCloud2 beam_ends(const sensor_msgs::msg::LaserScan & scan)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header = scan.header;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(scan.ranges.size());
  sensor_msgs::PointCloud2Iterator<float> point(cloud, "x");
  std::size_t count = 0;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    float range = scan.ranges[i];
    if (std::isinf(range) && range > 0.0F) {range = scan.range_max - 1e-4F;}
    if (!(range >= scan.range_min && range < scan.range_max)) {continue;}
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    point[0] = range * static_cast<float>(std::cos(angle));
    point[1] = range * static_cast<float>(std::sin(angle));
    point[2] = 0.0F;
    ++point;
    ++count;
  }
  modifier.resize(count);
  return cloud;
}

}  // namespace rover_sensors
