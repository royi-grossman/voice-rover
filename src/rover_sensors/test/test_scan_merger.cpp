#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <vector>

#include "rover_sensors/scan_merger.hpp"

using rover_sensors::Scan;
using rover_sensors::ScanMerger;

namespace
{

constexpr double kPi = std::numbers::pi;
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
constexpr std::size_t kBeams = 540;

/// Distance to something from a place in a direction.
using World = std::function<double(double x, double y, double angle)>;

/// The walls of a room around the origin.
World room(double half_length, double half_width)
{
  return [ = ](double x, double y, double angle) {
           const double c = std::cos(angle), s = std::sin(angle);
           const double along = c > 0 ? (half_length - x) / c : (-half_length - x) / c;
           const double across = s > 0 ? (half_width - y) / s : (-half_width - y) / s;
           return std::min(std::abs(c) < 1e-9 ? 1e9 : along, std::abs(s) < 1e-9 ? 1e9 : across);
         };
}

/// A round post in front of what else there is.
World with_post(const World & behind, double px, double py, double radius)
{
  return [ = ](double x, double y, double angle) {
           const double along = (px - x) * std::cos(angle) + (py - y) * std::sin(angle);
           const double aside = (py - y) * std::cos(angle) - (px - x) * std::sin(angle);
           const double rest = radius * radius - aside * aside;
           const double far = behind(x, y, angle);
           return along > 0 && rest > 0 ? std::min(far, along - std::sqrt(rest)) : far;
         };
}

Scan look(const World & world, double x, double y, double yaw)
{
  Scan scan{x, y, yaw, -404.0 / 540.0 * kPi, 2.0 * kPi / 540.0, 0.12, 12.0, {}};
  for (int i = 0; i < 405; ++i) {
    const double range = world(x, y, yaw + scan.angle_min + i * scan.step);
    scan.ranges.push_back(range > scan.range_max ? kInf : static_cast<float>(range));
  }
  return scan;
}

/// The two lidars of the robot.
std::vector<Scan> both(const World & world)
{
  return {look(world, 0.235, 0.18, 0.25 * kPi), look(world, -0.235, -0.18, -0.75 * kPi)};
}

double angle_of(std::size_t beam) {return -kPi + static_cast<double>(beam) * 2.0 * kPi / kBeams;}

TEST(ScanMerger, SeesARoomAllRoundAsOneLidarInTheMiddleWould)
{
  for (const auto & [length, width] : {std::pair{0.6, 0.5}, {2.0, 1.2}, {5.0, 0.8}, {8.0, 4.0}}) {
    const World world = room(length, width);
    const auto ranges = ScanMerger(kBeams, 12.0).merge(both(world));
    ASSERT_EQ(ranges.size(), kBeams);
    for (std::size_t i = 0; i < kBeams; ++i) {
      ASSERT_TRUE(std::isfinite(ranges[i])) << "gap at " << angle_of(i) << " in " << length;
      // In a corner the line between two points cuts it off a little.
      EXPECT_NEAR(ranges[i], world(0, 0, angle_of(i)), 0.03 + 0.02 * ranges[i]);
    }
  }
}

TEST(ScanMerger, FreeSpaceStaysFree)
{
  const auto ranges = ScanMerger(kBeams, 12.0).merge(both(room(50.0, 50.0)));
  for (const float range : ranges) {
    EXPECT_EQ(range, kInf);
  }
}

TEST(ScanMerger, FindsAThinPostOnEverySide)
{
  for (double angle = -kPi; angle < kPi; angle += 0.1) {
    const double x = 0.8 * std::cos(angle), y = 0.8 * std::sin(angle);
    const auto ranges = ScanMerger(kBeams, 12.0).merge(both(with_post(room(4, 4), x, y, 0.02)));
    const auto beam = static_cast<std::size_t>(std::lround((angle + kPi) * kBeams / (2 * kPi)));
    EXPECT_NEAR(ranges[beam % kBeams], 0.79, 0.03) << angle;
  }
}

TEST(ScanMerger, DoesNotClaimToSeeBehindAnEdge)
{
  // A post close to the front lidar: from the middle of the robot the wall beside it is seen past
  // the post, where the lidar itself sees the post. Unknown is right there, free would be wrong.
  const auto ranges = ScanMerger(kBeams, 12.0).merge(both(with_post(room(4, 4), 0.5, 0.45, 0.06)));
  int unknown = 0;
  for (const float range : ranges) {
    EXPECT_NE(range, kInf);
    unknown += std::isnan(range) ? 1 : 0;
  }
  EXPECT_LT(unknown, 40);
}

TEST(ScanMerger, WhatTheArmHidesIsUnknownNotFree)
{
  auto scans = both(room(3, 3));
  for (auto & scan : scans) {
    for (std::size_t i = 100; i < 140; ++i) {
      scan.ranges[i] = kNan;
    }
  }
  const auto ranges = ScanMerger(kBeams, 12.0).merge(scans);
  int unknown = 0;
  for (const float range : ranges) {
    EXPECT_NE(range, kInf);
    unknown += std::isnan(range) ? 1 : 0;
  }
  EXPECT_GT(unknown, 10);
}

TEST(ScanMerger, ForgetsTheScanBefore)
{
  ScanMerger merger(kBeams, 12.0);
  (void)merger.merge(both(room(1, 1)));
  EXPECT_EQ(merger.merge(both(room(50, 50))), merger.merge(both(room(50, 50))));
  EXPECT_EQ(merger.merge(both(room(50, 50)))[0], kInf);
}

}  // namespace
