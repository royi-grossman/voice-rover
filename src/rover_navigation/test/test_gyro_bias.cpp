#include <gtest/gtest.h>

#include <random>

#include "rover_navigation/gyro_bias.hpp"

using rover_navigation::GyroBias;

constexpr double kBias = 0.0008;

/// Heading reported after `seconds` at the true turn rate `rate`, with the bias and noise of the IMU.
double run(GyroBias & filter, double & now, double seconds, double speed, double rate)
{
  static std::mt19937 random(1);
  std::normal_distribution<double> noise(0.0, 0.004);
  double heading = 0.0;
  for (int i = 0; i < static_cast<int>(seconds * 100); ++i) {
    now += 0.01;
    if (i % 3 == 0) {filter.wheels(speed, rate, now);}
    heading += filter.correct(rate + kBias + noise(random), now) * 0.01;
  }
  return heading;
}

TEST(GyroBias, ParkedRobotKeepsItsHeading)
{
  GyroBias filter;
  double now = 100.0;
  EXPECT_LT(std::abs(run(filter, now, 600.0, 0.0, 0.0)), 0.01);
}

TEST(GyroBias, BiasLearnedAtRestIsRemovedWhileDriving)
{
  GyroBias filter;
  double now = 100.0;
  run(filter, now, 20.0, 0.0, 0.0);
  EXPECT_NEAR(filter.bias(), kBias, 0.0003);
  EXPECT_NEAR(run(filter, now, 60.0, 0.4, 0.3), 18.0, 0.03);
}

TEST(GyroBias, SlowTurnIsNotMistakenForBias)
{
  GyroBias filter;
  double now = 100.0;
  EXPECT_NEAR(run(filter, now, 60.0, 0.0, 0.01), 0.6 + 60 * kBias, 0.01);
  EXPECT_DOUBLE_EQ(filter.bias(), 0.0);
}
