#include <gtest/gtest.h>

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
