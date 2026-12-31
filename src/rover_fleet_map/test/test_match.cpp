#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "rover_fleet_map/match.hpp"
#include "rover_fleet_map/relation.hpp"

using rover_explore::Point;
using rover_explore::Pose2;
using rover_fleet_map::match;
using rover_fleet_map::walls;

namespace
{

void row(std::vector<Point> & points, Point from, Point to)
{
  const int n = static_cast<int>(rover_explore::distance(from, to) / 0.03);
  for (int i = 0; i <= n; ++i) {
    points.emplace_back(from.x + (to.x - from.x) * i / n, from.y + (to.y - from.y) * i / n);
  }
}

/// The corner of a hall, with a rack in it.
std::vector<Point> corner()
{
  std::vector<Point> points;
  row(points, {0.0, 5.0}, {8.0, 5.0});
  row(points, {8.0, 5.0}, {8.0, -3.0});
  row(points, {2.0, 3.0}, {5.0, 3.0});
  return points;
}

std::vector<Point> moved(const Pose2 & by, std::vector<Point> points)
{
  for (Point & p : points) {
    p = rover_fleet_map::apply(by, p);
  }
  return points;
}

}  // namespace

TEST(Match, FindsHowFarAScanIsOff)
{
  // Taken at the origin, but it thinks it was 20 cm further and turned by 2 degrees: the wall would
  // be on the map twice.
  const Pose2 wrong{0.15, -0.13, 0.035};
  const auto found = match(walls(corner()), moved(wrong, corner()), wrong);
  ASSERT_TRUE(found);
  EXPECT_NEAR(found->pose.x, 0.0, 0.01);
  EXPECT_NEAR(found->pose.y, 0.0, 0.01);
  EXPECT_NEAR(found->pose.yaw, 0.0, 0.002);
  EXPECT_GT(found->share, 0.95);
}

TEST(Match, AlongACorridorThePlaceStaysOpen)
{
  std::vector<Point> corridor;
  row(corridor, {-6.0, 1.0}, {6.0, 1.0});
  row(corridor, {-6.0, -1.0}, {6.0, -1.0});
  const Pose2 wrong{0.0, 0.1, 0.0};
  const auto found = match(walls(corridor), moved(wrong, corridor), wrong);
  ASSERT_TRUE(found);
  EXPECT_NEAR(found->pose.y, 0.0, 0.01);
  EXPECT_GT(found->covariance[0], 100.0 * found->covariance[4]) << "x is unknown, y is not";
}

TEST(Match, WhatOnlyOneOfThemSawDoesNotCount)
{
  auto seen = corner();
  row(seen, {-3.0, -2.0}, {-3.0, 2.0});
  const auto found = match(walls(corner()), seen, Pose2{});
  ASSERT_TRUE(found);
  EXPECT_NEAR(found->pose.x, 0.0, 0.01);
  EXPECT_LT(found->share, 0.85);
  std::vector<Point> elsewhere;
  row(elsewhere, {-9.0, -9.0}, {-9.0, 0.0});
  EXPECT_FALSE(match(walls(corner()), elsewhere, Pose2{}));
}
