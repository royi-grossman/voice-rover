#include <gtest/gtest.h>

#include "rover_navigation/prediction.hpp"

using rover_navigation::Prediction;
using rover_navigation::PredictionSettings;

namespace
{
const Prediction east({1.0, 2.0, 0.7, 0.0}, {});
}

TEST(Prediction, TheWayAheadCostsAndFades)
{
  EXPECT_GT(east.cost(1.2, 2.0), 190);
  EXPECT_GT(east.cost(1.2, 2.0), east.cost(2.5, 2.0));
  EXPECT_GT(east.cost(2.5, 2.0), 100);
}

TEST(Prediction, NothingBehindThePerson)
{
  EXPECT_EQ(east.cost(0.9, 2.0), 0);
  EXPECT_EQ(east.cost(-1.0, 2.0), 0);
}

TEST(Prediction, FallsOffToBothSidesAlike)
{
  EXPECT_LT(east.cost(1.5, 2.6), east.cost(1.5, 2.3));
  EXPECT_NEAR(east.cost(1.5, 2.6), east.cost(1.5, 1.4), 1);
  EXPECT_EQ(east.cost(1.5, 3.7), 0);
}

TEST(Prediction, NeverAnObstacle)
{
  PredictionSettings settings;
  settings.cost = 252.0;
  EXPECT_LE(Prediction({0, 0, 1, 0}, settings).cost(0, 0), 252);
}

TEST(Prediction, NobodyWhoStandsOrIsImpossiblyFast)
{
  EXPECT_FALSE(Prediction({0, 0, 0.1, 0.1}, {}).walks());
  EXPECT_FALSE(Prediction({0, 0, 3.0, 0.0}, {}).walks());
  EXPECT_EQ(Prediction({0, 0, 0.0, 0.0}, {}).cost(0.0, 0.0), 0);
}

TEST(Prediction, NothingOutsideTheBounds)
{
  const Prediction slanted({0.0, 0.0, -0.5, 0.5}, {});
  const auto [x0, y0, x1, y1] = slanted.bounds();
  for (double x = -6.0; x < 6.0; x += 0.1) {
    for (double y = -6.0; y < 6.0; y += 0.1) {
      if (x < x0 || x > x1 || y < y0 || y > y1) {
        ASSERT_EQ(slanted.cost(x, y), 0) << x << ", " << y;
      }
    }
  }
}
