#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "rover_navigation/turning_room.hpp"

using rover_navigation::Mount;

namespace
{

constexpr int kRays = 360;
constexpr double kStep = 2.0 * M_PI / kRays;
constexpr float kNothing = std::numeric_limits<float>::infinity();

/// Is there no room to turn with a leg of 0.1 m, `distance` away from the lidar at `degrees`?
bool leg_at(int degrees, double distance, const Mount & mount, int min_points = 3)
{
  std::vector<float> ranges(kRays, kNothing);
  const int half = static_cast<int>(std::atan2(0.05, distance) / kStep);
  for (int i = -half; i <= half; ++i) {
    ranges[static_cast<std::size_t>((180 + degrees + i + kRays) % kRays)] =
      static_cast<float>(distance);
  }
  return rover_navigation::crowded(ranges, -M_PI, kStep, 0.12, mount, 0.55, min_points);
}

}  // namespace

TEST(TurningRoom, SeesALegOnEverySide)
{
  for (int degrees = -180; degrees < 180; degrees += 15) {
    EXPECT_TRUE(leg_at(degrees, 0.5, {})) << degrees;
    EXPECT_FALSE(leg_at(degrees, 0.6, {})) << degrees;
  }
}

TEST(TurningRoom, MeasuresFromTheAxisNotFromTheLidar)
{
  const Mount in_front{0.05, 0.0, 0.0};
  EXPECT_FALSE(leg_at(0, 0.52, in_front));
  EXPECT_TRUE(leg_at(180, 0.58, in_front));
  const Mount turned{0.05, 0.0, M_PI};
  EXPECT_TRUE(leg_at(0, 0.58, turned));
}

TEST(TurningRoom, IgnoresStrayReadings)
{
  std::vector<float> ranges(kRays, kNothing);
  ranges[10] = ranges[200] = 0.4F;                  // two are noise
  ranges[50] = ranges[51] = ranges[52] = 0.05F;     // closer than the lidar can measure
  ranges[90] = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(rover_navigation::crowded(ranges, -M_PI, kStep, 0.12, {}, 0.55, 3));
  ranges[201] = 0.4F;
  EXPECT_TRUE(rover_navigation::crowded(ranges, -M_PI, kStep, 0.12, {}, 0.55, 3));
}

TEST(StepAway, OneReadingBesideTheRobot)
{
  std::vector<float> ranges(kRays, kNothing);
  ranges[kRays / 2] = 0.60F;  // straight ahead
  const auto room = [&](double ahead) {
      return rover_navigation::room_at(ranges, -M_PI, kStep, 0.12, {}, ahead, 0.29, 0.23);
    };
  EXPECT_NEAR(room(0.0), 0.31, 0.02);
  EXPECT_NEAR(room(-0.3), 0.61, 0.02);
  EXPECT_NEAR(room(0.3), 0.01, 0.02);
}

namespace
{

/// Is there somebody within 0.45 m of the robot in a scan with a flat thing `width` wide, facing the
/// robot `distance` from its middle at `degrees`, `before` a wall 3 m away or else nothing?
bool legs_at(int degrees, double distance, double width, bool before_a_wall = false)
{
  std::vector<float> ranges(540, before_a_wall ? 3.0F : kNothing);
  const double step = 2.0 * M_PI / 540;
  for (int i = 0; i < 540; ++i) {
    const double off = std::remainder(-M_PI + i * step - degrees * M_PI / 180, 2.0 * M_PI);
    if (std::abs(off) < 1.5 && std::abs(std::tan(off)) * distance <= width / 2) {
      ranges[static_cast<std::size_t>(i)] = static_cast<float>(distance / std::cos(off));
    }
  }
  return rover_navigation::legs_near(ranges, -M_PI, step, 0.1, {}, 0.29, 0.23, 0.45);
}

}  // namespace

TEST(Legs, AreSeenOnEverySideAlsoWhereTheScanBegins)
{
  for (int degrees = -180; degrees < 180; degrees += 15) {
    EXPECT_TRUE(legs_at(degrees, 0.65, 0.12)) << degrees;
    EXPECT_TRUE(legs_at(degrees, 0.65, 0.30, true)) << degrees;
    EXPECT_FALSE(legs_at(degrees, 0.90, 0.12)) << degrees;
  }
}

TEST(Legs, ATableOrAPileIsTooWide)
{
  EXPECT_FALSE(legs_at(180, 0.65, 0.60));
  EXPECT_FALSE(legs_at(180, 0.65, 0.45, true));
}

TEST(Legs, APieceOfAWallBehindSomethingElseIsNone)
{
  std::vector<float> ranges(540, 0.35F);  // things close all round, a gap with a wall in it
  std::fill_n(ranges.begin() + 100, 10, 0.6F);
  EXPECT_FALSE(rover_navigation::legs_near(
      ranges, -M_PI, 2.0 * M_PI / 540, 0.1, {}, 0.29, 0.23, 0.45));
}

TEST(Legs, NothingAndNoiseAreNone)
{
  std::vector<float> ranges(540, kNothing);
  EXPECT_FALSE(rover_navigation::legs_near(ranges, -M_PI, 0.0116, 0.1, {}, 0.29, 0.23, 0.45));
  ranges[7] = ranges[8] = 0.6F;
  EXPECT_FALSE(rover_navigation::legs_near(ranges, -M_PI, 0.0116, 0.1, {}, 0.29, 0.23, 0.45));
}
