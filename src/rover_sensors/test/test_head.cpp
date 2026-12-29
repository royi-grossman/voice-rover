#include <gtest/gtest.h>

#include "rover_sensors/head.hpp"

using rover_sensors::Stillness;
using rover_sensors::Views;

TEST(Stillness, NoPictureCountsWhileTheHeadTurns)
{
  Stillness head;
  EXPECT_FALSE(head.still(1.0));  // nothing known yet
  double time = 0.0;
  for (; time < 2.0; time += 0.04) {
    head.report(time, 0.35);
                                                            }
  EXPECT_TRUE(head.still(1.9));
  double position = 0.35;
  for (; time < 2.5; time += 0.04) {
    head.report(time, position += 0.02);
                                                                        }
  EXPECT_FALSE(head.still(2.3));
  EXPECT_FALSE(head.still(head.newest()));
  for (; time < 3.5; time += 0.04) {
    head.report(time, position);
                                                                }
  EXPECT_TRUE(head.still(3.4));
  EXPECT_FALSE(head.still(2.5));  // a picture from the turn stays useless
}

TEST(Stillness, StartsAgainWithTheClock)
{
  Stillness head;
  head.report(500.0, 0.35);
  head.report(0.1, 0.35);
  EXPECT_FALSE(head.still(0.1));
  head.report(1.0, 0.35);
  EXPECT_TRUE(head.still(1.0));
}

TEST(TurnTime, KeepsToSpeedAndAcceleration)
{
  for (const double angle : {0.05, 0.35, -0.35, 1.2}) {
    const double t = rover_sensors::turn_time(angle, 1.0, 4.0);
    EXPECT_LE(1.5 * std::abs(angle) / t, 1.0 + 1e-9);
    EXPECT_LE(6.0 * std::abs(angle) / (t * t), 4.0 + 1e-9);
  }
  EXPECT_LT(rover_sensors::turn_time(0.35, 1.0, 4.0), 0.8);
}

TEST(Views, GoBackToDrivingWhenNobodyAsksAnyMore)
{
  Views views({{"driving", 0.35}, {"down", 0.7}}, "driving", 2.0);
  EXPECT_EQ(views.wanted(0.0), "driving");
  EXPECT_TRUE(views.ask("down", 10.0));
  EXPECT_EQ(views.wanted(11.9), "down");
  EXPECT_TRUE(views.ask("down", 11.9));
  EXPECT_EQ(views.wanted(13.8), "down");
  EXPECT_EQ(views.wanted(14.0), "driving");
  EXPECT_FALSE(views.ask("sideways", 15.0));
  EXPECT_EQ(views.wanted(15.0), "driving");
}
