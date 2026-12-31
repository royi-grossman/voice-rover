#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "rover_fleet_map/relation.hpp"

using namespace rover_fleet_map;  // NOLINT

namespace
{

constexpr double kCell = 0.05;

struct Box
{
  double x0, y0, x1, y1;
};

/// A hall of 24 x 14 m with six racks that look alike, 3 m apart.
std::vector<Box> hall()
{
  std::vector<Box> boxes{{0, 0, 24, 0.1}, {0, 13.9, 24, 14}, {0, 0, 0.1, 14}, {23.9, 0, 24, 14}};
  for (int i = 0; i < 6; ++i) {
    boxes.push_back({4.0 + 3 * i, 3.0, 5.0 + 3 * i, 11.0});
  }
  return boxes;
}

/// The part of the hall between two x, as a robot draws it whose map lies `drift` off: what is at p
/// in the hall is at inverse(drift)(p) on its map.
Grid drawn(double from, double to, Pose2 drift, const std::vector<Box> & boxes = hall())
{
  const int width = 560;
  const int height = 360;
  std::vector<int8_t> cells(static_cast<std::size_t>(width) * height, Grid::kUnknown);
  const Grid empty(width, height, kCell, {-2.0, -2.0}, cells);
  for (std::size_t i = 0; i < cells.size(); ++i) {
    const Point p = apply(drift, empty.centre(empty.cell(i)));
    if (p.x < from || p.x > to || p.y < 0 || p.y > 14) {continue;}
    cells[i] = 0;
    for (const Box & b : boxes) {
      if (p.x < b.x0 || p.x > b.x1 || p.y < b.y0 || p.y > b.y1) {continue;}
      // A lidar sees the outside of a box.
      const double depth = std::min({p.x - b.x0, b.x1 - p.x, p.y - b.y0, b.y1 - p.y});
      cells[i] = depth < 0.1 ? 100 : Grid::kUnknown;
    }
  }
  return {width, height, kCell, {-2.0, -2.0}, cells};
}

Signs seen(const Signs & signs, Pose2 drift)
{
  Signs result;
  for (const auto & [name, p] : signs) {
    result[name] = apply(inverse(drift), p);
  }
  return result;
}

const Signs kSigns{{"area A", {4.0, 7.0}}, {"area B", {16.0, 5.0}}, {"area C", {13.0, 9.0}}};

void expect_near(Pose2 a, Pose2 b, double metres = 0.05, double angle = 0.006)
{
  EXPECT_NEAR(a.x, b.x, metres);
  EXPECT_NEAR(a.y, b.y, metres);
  EXPECT_NEAR(a.yaw, b.yaw, angle);
}

}  // namespace

TEST(Motion, InverseUndoesIt)
{
  const Pose2 m{1.0, -2.0, 0.7};
  const Pose2 back = apply(inverse(m), apply(m, Pose2{3.0, 4.0, -0.2}));
  expect_near(back, {3.0, 4.0, -0.2}, 1e-9, 1e-9);
}

TEST(Relation, FindsTheDriftBetweenTwoMaps)
{
  const Pose2 drift{0.18, -0.12, 0.012};
  const auto r = relate(drawn(0, 15, {}), {}, drawn(9, 24, drift), {}, {}, {});
  EXPECT_TRUE(r.matched);
  EXPECT_FALSE(r.refused);
  EXPECT_GT(r.share, 0.8);
  expect_near(r.shift, drift);
}

TEST(Relation, MapsThatDoNotOverlapStayAsTheyAre)
{
  const Pose2 now{0.1, 0.0, 0.0};
  const auto r = relate(drawn(0, 8, {}), {}, drawn(16, 24, {}), {}, now, now);
  EXPECT_FALSE(r.matched);
  expect_near(r.shift, now, 1e-9, 1e-9);
}

TEST(Relation, AMatchOneAisleOffIsRefusedByTheSigns)
{
  // Where the robot believes to be the racks fit perfectly, one aisle too far.
  const Grid racks = drawn(6, 18, {});
  const Pose2 wrong{3.0, 0.0, 0.0};
  const auto blind = relate(racks, {}, racks, {}, wrong, wrong);
  EXPECT_TRUE(blind.matched) << "without signs nothing speaks against it";
  const auto r = relate(racks, kSigns, racks, kSigns, wrong, wrong);
  EXPECT_TRUE(r.refused);
  expect_near(r.shift, {});  // and the signs lead to the right one
}

TEST(Relation, AWrongMatchIsNotTakenWhenTheSignsAreAllThereIs)
{
  // The second map shows a rack that is not on the first one at all, where another stands.
  const Grid first = drawn(0, 9, {});
  const Pose2 off{3.0, 0.0, 0.0};
  const Grid second = drawn(3, 9, off);
  RelationParams params;
  const Signs signs{{"area A", {4.0, 7.0}}};
  const auto r = relate(first, signs, second, seen(signs, {0.05, 0.0, 0.0}), {}, {}, params);
  EXPECT_LT(std::abs(r.shift.x), 0.5);
}

TEST(Relation, WithoutSignsALongWayIsRefused)
{
  const Grid racks = drawn(6, 18, {});
  const auto r = relate(racks, {}, racks, {}, {3.0, 0.0, 0.0}, {});
  EXPECT_TRUE(r.refused);
  EXPECT_FALSE(r.matched);
  expect_near(r.shift, {3.0, 0.0, 0.0}, 1e-9, 1e-9);
}

TEST(Relation, OneMisreadSignOfThreeDoesNotStopIt)
{
  Signs wrong = kSigns;
  wrong["area C"].x += 5.0;
  const auto r = relate(drawn(0, 18, {}), kSigns, drawn(3, 24, {}), wrong, {}, {});
  EXPECT_TRUE(r.matched);
}

TEST(Join, FillsWhatTheOtherKnowsAndKeepsItsOwn)
{
  const Pose2 drift{0.15, 0.1, 0.01};
  const Grid first = drawn(0, 13, {});
  const Grid second = drawn(10, 24, drift);
  const Grid all = join(first, {{&second, drift}});
  EXPECT_TRUE(all.free(all.cell(Point{2.0, 7.0})));
  EXPECT_TRUE(all.free(all.cell(Point{22.0, 1.0})));
  EXPECT_GE(all.at(Point{23.95, 7.0}), Grid::kOccupied);
  EXPECT_LT(all.at(Point{-1.0, 7.0}), 0);
  // What the first one knows is untouched, cell for cell.
  for (std::size_t i = 0; i < first.size(); ++i) {
    const Cell c = first.cell(i);
    if (first.at(c) >= 0) {ASSERT_EQ(all.at(first.centre(c)), first.at(c));}
  }
}

TEST(Fleet, ThreeRobotsOneOfThemWithoutAMap)
{
  Fleet fleet({"one", "two", "three"});
  const Pose2 two{0.1, 0.05, 0.005};
  const Pose2 three{-0.1, 0.15, -0.006};
  fleet.set_map("one", drawn(0, 10, {}));
  fleet.set_signs("one", kSigns);
  fleet.set_map("two", drawn(6, 18, two));
  EXPECT_EQ(fleet.correct().size(), 1U);
  EXPECT_FALSE(fleet.joined("three"));
  // The third one only meets the second.
  fleet.set_map("three", drawn(14, 24, three));
  const auto results = fleet.correct();
  EXPECT_TRUE(results.at("two").matched);
  EXPECT_TRUE(results.at("three").matched);
  expect_near(fleet.shift("two"), two);
  expect_near(fleet.shift("three"), three, 0.08, 0.01);
  // Everybody sees the whole hall on his own map.
  const auto map = fleet.joined("three");
  ASSERT_TRUE(map);
  EXPECT_TRUE(map->free(map->cell(apply(inverse(three), Point{2.0, 7.0}))));
  const Point p = apply(fleet.between("one", "three"), Point{2.0, 7.0});
  EXPECT_NEAR(p.x, apply(inverse(three), Point{2.0, 7.0}).x, 0.15);
  fleet.reset();
  expect_near(fleet.shift("three"), {}, 1e-9, 1e-9);
}

TEST(Spread, DrivingTheSameWayAgainAddsNothing)
{
  std::vector<Point> way;
  for (int i = 0; i <= 40; ++i) {
    way.push_back({0.25 * i, 0.0});
                                                                }
  const auto once = spread(way, 0.5);
  EXPECT_EQ(once.size(), 21U);
  for (int i = 40; i >= 0; --i) {
    way.push_back({0.25 * i, 0.1});
                                                                }
  EXPECT_EQ(spread(way, 0.5), once);
  way.push_back({5.0, 0.6});
  EXPECT_EQ(spread(way, 0.5).back(), way.size() - 1) << "a new place";
}

TEST(Fleet, FollowsAMapThatDriftsOn)
{
  Fleet fleet({"one", "two"});
  fleet.set_map("one", drawn(0, 16, {}));
  fleet.set_signs("one", kSigns);
  for (int i = 1; i <= 10; ++i) {
    const Pose2 drift{0.1 * i, 0.03 * i, 0.003 * i};
    fleet.set_map("two", drawn(5, 24, drift));
    fleet.set_signs("two", seen(kSigns, drift));
    fleet.correct();
    expect_near(fleet.shift("two"), drift);
  }
}
