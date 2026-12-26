#include <gtest/gtest.h>

#include <vector>

#include "rover_navigation/low_things.hpp"

using rover_navigation::LowThings;
using rover_navigation::Point3;

namespace
{

/// The front edge of a pallet, 0.5 m wide and `x` metres away.
std::vector<Point3> edge(double x, double height = 0.14)
{
  std::vector<Point3> points;
  for (double y = -0.24; y < 0.25; y += 0.02) {
    points.push_back({x + 0.01, y, height});
  }
  return points;
}

void watch(
  LowThings & things, double from, double seconds, const std::vector<Point3> & camera,
  const std::vector<Point3> & lidar = {})
{
  for (double t = from; t < from + seconds; t += 0.2) {
    things.update(t, camera, lidar, 0.0, 0.0);
  }
}

}  // namespace

TEST(LowThings, KeepsAPalletThatLeavesTheView)
{
  LowThings things;
  watch(things, 0.0, 1.0, edge(1.0));
  ASSERT_EQ(things.points().size(), 10U);
  for (const Point3 & p : things.points()) {
    EXPECT_NEAR(p.x, 1.025, 1e-6);
  }
  watch(things, 1.0, 120.0, {});  // the robot stands beside it
  EXPECT_EQ(things.points().size(), 10U);
}

TEST(LowThings, WorksOnBothSidesOfTheOrigin)
{
  LowThings things;
  watch(things, 0.0, 1.0, edge(-1.0));
  ASSERT_EQ(things.points().size(), 10U);
  for (const Point3 & p : things.points()) {
    EXPECT_NEAR(p.x, -0.975, 1e-6);
    EXPECT_LT(std::abs(p.y), 0.25);
  }
}

TEST(LowThings, ForgetsItWhenTheFloorIsSeenThere)
{
  LowThings things;
  watch(things, 0.0, 1.0, edge(1.0));
  watch(things, 1.0, 0.2, edge(1.0, 0.0));
  EXPECT_TRUE(things.points().empty());
}

TEST(LowThings, LeavesPeopleAndWallsToTheLidar)
{
  LowThings things;
  watch(things, 0.0, 5.0, edge(1.0), {{1.1, 0.0, 0.26}});  // a leg above the foot
  for (const Point3 & p : things.points()) {
    EXPECT_GT(std::hypot(p.x - 1.1, p.y), 0.14);
  }
  EXPECT_LT(things.points().size(), 6U);
}

TEST(LowThings, IgnoresWhatPassesBy)
{
  LowThings things;
  for (int i = 0; i < 20; ++i) {  // 0.5 m/s
    things.update(0.2 * i, {{0.5 + 0.1 * i, 0.0, 0.1}}, {}, 0.0, 0.0);
  }
  EXPECT_TRUE(things.points().empty());
}

TEST(LowThings, ForgetsWhatIsFarAway)
{
  LowThings things;
  watch(things, 0.0, 1.0, edge(1.0));
  things.update(1.2, {}, {}, -4.0, 0.0);
  EXPECT_TRUE(things.points().empty());
}

TEST(LowThings, IgnoresTheFloorAndWhatTheLidarSees)
{
  LowThings things;
  watch(things, 0.0, 1.0, edge(1.0, 0.03));
  watch(things, 1.0, 1.0, edge(2.0, 0.3));
  EXPECT_TRUE(things.points().empty());
}
