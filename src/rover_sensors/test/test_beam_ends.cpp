#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include "rover_sensors/beam_ends.hpp"

TEST(BeamEnds, AreWhereTheBeamsEndAndNoneWhereNothingIsKnown)
{
  sensor_msgs::msg::LaserScan scan;
  scan.header.frame_id = "lidar_front_link";
  scan.angle_min = 0.0F;
  scan.angle_increment = 1.5707964F;
  scan.range_min = 0.1F;
  scan.range_max = 12.0F;
  scan.ranges = {
    2.0F, std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN(), 0.05F,
    3.0F};
  const auto cloud = rover_sensors::beam_ends(scan);
  EXPECT_EQ(cloud.header.frame_id, "lidar_front_link");
  ASSERT_EQ(cloud.width * cloud.height, 3U);
  std::vector<float> xyz;
  for (sensor_msgs::PointCloud2ConstIterator<float> p(cloud, "x"); p != p.end(); ++p) {
    xyz.insert(xyz.end(), {p[0], p[1], p[2]});
  }
  const std::vector<float> expected{2.0F, 0.0F, 0.0F, 0.0F, 12.0F, 0.0F, 3.0F, 0.0F, 0.0F};
  ASSERT_EQ(xyz.size(), expected.size());
  for (std::size_t i = 0; i < xyz.size(); ++i) {
    EXPECT_NEAR(xyz[i], expected[i], 1e-3) << i;
  }
}
