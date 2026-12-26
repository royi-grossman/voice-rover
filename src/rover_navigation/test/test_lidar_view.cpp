#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include "rover_navigation/lidar_view.hpp"

using rover_navigation::LidarView;

namespace
{
constexpr double STEP = M_PI / 180.0;

LidarView all_round(float range)
{
  return {1.0, 2.0, 0.5, -M_PI, STEP, 0.1, std::vector<float>(360, range)};
}
}  // namespace

TEST(LidarView, SeesThroughWhatIsNearerThanTheWall)
{
  const auto view = all_round(3.0);
  for (double angle = -3.1; angle < 3.1; angle += 0.1) {
    const double c = std::cos(angle), s = std::sin(angle);
    EXPECT_TRUE(view.sees_through(1.0 + 2.0 * c, 2.0 + 2.0 * s, 0.05, 0.15));
    EXPECT_FALSE(view.sees_through(1.0 + 2.9 * c, 2.0 + 2.9 * s, 0.05, 0.15));
  }
  EXPECT_FALSE(view.sees_through(1.05, 2.0, 0.05, 0.15)) << "too near to be measured";
}

TEST(LidarView, OneRayThatEndsThereIsEnough)
{
  auto view = all_round(std::numeric_limits<float>::infinity());
  EXPECT_TRUE(view.sees_through(1.0 + 2.0 * std::cos(0.5), 2.0 + 2.0 * std::sin(0.5), 0.05, 0.15));
  view.ranges[180] = 1.9;  // straight ahead
  EXPECT_FALSE(view.sees_through(1.0 + 2.0 * std::cos(0.5), 2.0 + 2.0 * std::sin(0.5), 0.05, 0.15));
  view.ranges[180] = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(view.sees_through(1.0 + 2.0 * std::cos(0.5), 2.0 + 2.0 * std::sin(0.5), 0.05, 0.15));
}

TEST(LidarView, NothingIsKnownWhereItDoesNotLook)
{
  auto view = all_round(5.0);
  view.ranges.resize(180);  // the right half only
  view.yaw = 0.0;
  EXPECT_TRUE(view.sees_through(1.0, 0.0, 0.05, 0.15));
  EXPECT_FALSE(view.sees_through(1.0, 4.0, 0.05, 0.15));
}
