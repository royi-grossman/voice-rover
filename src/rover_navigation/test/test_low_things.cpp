#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "rover_navigation/low_things.hpp"

using rover_navigation::LowThings;
using rover_navigation::LowThingsParams;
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

/// Without the unseen floor beside a thing.
LowThingsParams only_what_was_seen()
{
  LowThingsParams params;
  params.unseen = 0.0;
  return params;
}

/// Points 0.02 m apart that fill a rectangle.
std::vector<Point3> area(double x0, double y0, double x1, double y1, double height)
{
  std::vector<Point3> points;
  for (double x = x0 + 0.01; x < x1; x += 0.02) {
    for (double y = y0 + 0.01; y < y1; y += 0.02) {
      points.push_back({x, y, height});
    }
  }
  return points;
}

std::vector<Point3> both(std::vector<Point3> a, const std::vector<Point3> & b)
{
  a.insert(a.end(), b.begin(), b.end());
  return a;
}

bool covers(const LowThings & things, double x, double y)
{
  for (const Point3 & p : things.points()) {
    if (std::abs(p.x - x) < 0.026 && std::abs(p.y - y) < 0.026) {return true;}
  }
  return false;
}

}  // namespace

TEST(LowThings, KeepsAPalletThatLeavesTheView)
{
  LowThings things(only_what_was_seen());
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
  LowThings things(only_what_was_seen());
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
  LowThings things(only_what_was_seen());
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

// The default hall run touched a pallet of which the camera had seen only the far end: on the curve
// towards the near one it stayed just outside the picture.
TEST(LowThings, UnseenFloorBesideAThingBelongsToIt)
{
  LowThings things;
  const auto far_end = area(1.0, 0.0, 1.8, 0.4, 0.14);
  const auto floor_beside = area(0.8, -0.8, 1.0, 0.4, 0.0);
  watch(things, 0.0, 1.0, both(far_end, floor_beside));
  EXPECT_TRUE(covers(things, 1.4, 0.2)) << "what was seen";
  EXPECT_TRUE(covers(things, 1.1, -0.3)) << "the near end, which was not";
  EXPECT_FALSE(covers(things, 0.9, -0.3)) << "floor that was seen";
  EXPECT_FALSE(covers(things, 1.1, -0.5)) << "no further than 0.4 m";

  // The camera looks there in the end, and the pallet ends at -0.2.
  watch(
    things, 1.0, 1.0, both(area(1.0, -0.2, 1.8, 0.0, 0.14), area(0.8, -0.8, 1.8, -0.2, 0.0)));
  EXPECT_TRUE(covers(things, 1.1, -0.1));
  EXPECT_FALSE(covers(things, 1.1, -0.3));
}

TEST(LowThings, DoesNotReachAcrossFloorThatWasSeen)
{
  LowThings things;
  // Seen floor all round it, a strip 0.1 m wide.
  const auto ring = both(
    both(area(0.9, -0.1, 1.0, 0.5, 0.0), area(1.4, -0.1, 1.5, 0.5, 0.0)),
    both(area(0.9, -0.1, 1.5, 0.0, 0.0), area(0.9, 0.4, 1.5, 0.5, 0.0)));
  watch(things, 0.0, 1.0, both(area(1.0, 0.0, 1.4, 0.4, 0.14), ring));
  EXPECT_TRUE(covers(things, 1.2, 0.2));
  EXPECT_FALSE(covers(things, 0.8, 0.2));
  EXPECT_FALSE(covers(things, 1.2, -0.2));
}

TEST(LowThings, WhereTheRobotStandsThereIsFloor)
{
  LowThings things;
  for (double t = 0.0; t < 1.0; t += 0.2) {
    things.update(t, area(0.4, -0.3, 0.6, 0.3, 0.14), {}, 0.1, 0.0);
  }
  EXPECT_TRUE(covers(things, 0.5, 0.0));
  EXPECT_FALSE(covers(things, 0.3, 0.0));
}

TEST(LowThings, SightingsOfNeighbouringCellsCountTogether)
{
  // From a moving robot a row of the picture meets the pallet somewhere else each time.
  LowThings things(only_what_was_seen());
  things.update(0.0, {{1.01, 0.0, 0.14}}, {}, 0.0, 0.0);
  things.update(0.3, {{1.06, 0.0, 0.14}}, {}, 0.0, 0.0);
  EXPECT_TRUE(things.points().empty());
  things.update(0.6, {{1.02, 0.0, 0.14}}, {}, 0.0, 0.0);
  EXPECT_FALSE(things.points().empty());
}

TEST(FloorBetweenRows, FillsTheGapsButNotAcrossAThing)
{
  constexpr double kNothing = std::numeric_limits<double>::quiet_NaN();
  // Three rows of three points: floor, a pallet, nothing measured in the last row.
  const std::vector<Point3> picture{
    {2.00, 0.0, 0.0}, {2.00, 0.1, 0.0}, {2.00, 0.2, 0.0},
    {1.85, 0.0, 0.0}, {1.85, 0.1, 0.14}, {1.85, 0.2, 0.0},
    {1.70, 0.0, 0.0}, {1.70, 0.1, 0.0}, {kNothing, kNothing, kNothing}};
  const auto floor = rover_navigation::floor_between_rows(picture, 3, LowThingsParams{});
  bool first = false;
  bool last = false;
  for (const Point3 & p : floor) {
    EXPECT_NE(p.y, 0.1) << "the pallet's column";
    first = first || (p.y == 0.0 && std::abs(p.x - 1.78) < 0.02);
    last = last || (p.y == 0.2 && std::abs(p.x - 1.92) < 0.02);
    EXPECT_FALSE(p.y == 0.2 && p.x < 1.85) << "nothing measured there";
  }
  EXPECT_TRUE(first && last);
}
