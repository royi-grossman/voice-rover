#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include "rover_places/registry.hpp"

using rover_explore::Grid;
using namespace rover_places;  // NOLINT(build/namespaces)

namespace
{

Grid free_room()
{
  return {200, 200, 0.05, {-5.0, -5.0}, std::vector<int8_t>(40000, 0)};
}

void paint(Grid & grid, Point from, Point to, int8_t value)
{
  const auto a = grid.cell(from);
  const auto b = grid.cell(to);
  const int w = b.x - a.x;
  const int h = b.y - a.y;
  grid.patch(a, w, h, std::vector<int8_t>(static_cast<std::size_t>(w * h), value));
}

/// A view of a tag at (x, y) facing `yaw`, from `range` metres along its normal.
std::optional<Sighting> view(
  double stamp, double x, double y, double yaw, double range = 1.5, double off_axis = 0.0)
{
  const double a = yaw + off_axis;
  return evaluate_sighting(
    stamp, {x, y, 0.44}, {std::cos(yaw), std::sin(yaw), 0.0},
    {x + range * std::cos(a), y + range * std::sin(a), 0.4}, {});
}

void feed(Registry & r, int id, double t0, int n, double x, double y, double yaw)
{
  for (int i = 0; i < n; ++i) {
    r.add_sighting(id, *view(t0 + 1.5 * i, x, y, yaw));
  }
}

Registry registry() {return Registry({{1, "area A"}, {2, "area B"}});}

std::optional<Place> named(const std::vector<Place> & places, const std::string & name)
{
  for (const auto & p : places) {
    if (p.name == name) {return p;}
  }
  return std::nullopt;
}

}  // namespace

TEST(Sighting, RejectsFarGrazingAndTiltedViews)
{
  EXPECT_TRUE(view(0, 0, 0, 0));
  EXPECT_FALSE(view(0, 0, 0, 0, 5.0));
  EXPECT_FALSE(view(0, 0, 0, 0, 1.5, 1.3));
  EXPECT_FALSE(evaluate_sighting(0, {0, 0, 0.4}, {0.7, 0.0, 0.7}, {1.5, 0, 0.4}, {}));
}

TEST(Sighting, NormalAlwaysPointsAtTheCamera)
{
  const auto s = evaluate_sighting(0, {0, 0, 0.4}, {-1, 0, 0}, {1.5, 0, 0.4}, {});
  ASSERT_TRUE(s);
  EXPECT_NEAR(s->normal.x, 1.0, 1e-9);
}

TEST(Registry, NeedsSeveralConsistentSightings)
{
  auto r = registry();
  const auto map = free_room();
  feed(r, 1, 0.0, 4, 1.0, 1.0, 0.0);
  EXPECT_TRUE(r.places(&map).empty());
  feed(r, 1, 10.0, 1, 1.0, 1.0, 0.0);
  const auto places = r.places(&map);
  ASSERT_EQ(places.size(), 1U);
  EXPECT_EQ(places[0].name, "area A");
  EXPECT_EQ(places[0].observations, 5U);
  EXPECT_NEAR(places[0].sign_distance, 0.8, 1e-6);
}

TEST(Registry, ScatteredFalseDetectionsNeverBecomeAPlace)
{
  auto r = registry();
  const auto map = free_room();
  for (int i = 0; i < 30; ++i) {
    r.add_sighting(1, *view(2.0 * i, -3.0 + 0.7 * (i % 9), -3.0 + 0.9 * (i % 7), 0.0));
    if (i < 8) {
      EXPECT_TRUE(r.places(&map).empty());
    }
  }
  EXPECT_FALSE(r.add_sighting(7, *view(100.0, 0, 0, 0)));  // unknown id
}

TEST(Registry, RepeatsFromAParkedRobotCountOncePerSecond)
{
  auto r = registry();
  EXPECT_TRUE(r.add_sighting(1, *view(0.0, 0, 0, 0)));
  EXPECT_FALSE(r.add_sighting(1, *view(0.1, 0, 0, 0)));
  EXPECT_TRUE(r.add_sighting(1, *view(1.2, 0, 0, 0)));
}

TEST(Registry, OutliersDoNotMoveAPlace)
{
  auto r = registry();
  feed(r, 1, 0.0, 10, 1.0, 1.0, 0.0);
  feed(r, 1, 100.0, 6, 3.0, -2.0, 0.0);  // wrong, but fewer
  r.add_sighting(1, *view(200.0, 1.4, 1.0, 0.0));
  const auto estimate = r.estimate(1);
  ASSERT_TRUE(estimate);
  EXPECT_NEAR(estimate->tag.x, 1.0, 1e-6);
  EXPECT_NEAR(estimate->tag.y, 1.0, 1e-6);
}

TEST(Registry, KeepsTheTwoFacesOfASignApart)
{
  auto r = registry();
  const auto map = free_room();
  feed(r, 1, 0.0, 8, 1.0, 0.0, 0.0);
  auto first = r.places(&map);
  feed(r, 1, 50.0, 9, 0.96, 0.0, M_PI);  // the back, slightly better known
  const auto estimate = r.estimate(1);
  ASSERT_TRUE(estimate);
  EXPECT_NEAR(estimate->normal.x, 1.0, 1e-6);  // no flapping
  feed(r, 1, 100.0, 30, 0.96, 0.0, M_PI);
  EXPECT_NEAR(r.estimate(1)->normal.x, -1.0, 1e-6);
}

TEST(Standing, IsInFrontOfTheSignAndFacesIt)
{
  const auto map = free_room();
  const auto pose = standing_pose(map, {1.0, 1.0}, {0.0, 1.0});
  ASSERT_TRUE(pose);
  EXPECT_NEAR(pose->x, 1.0, 1e-9);
  EXPECT_NEAR(pose->y, 1.8, 1e-9);
  EXPECT_NEAR(pose->yaw, -M_PI_2, 1e-9);
}

TEST(Standing, MovesAsideWhenBlockedAndGivesUpWhenWalledIn)
{
  auto map = free_room();
  paint(map, {0.8, 1.6}, {1.2, 2.0}, 100);
  const auto pose = standing_pose(map, {1.0, 1.0}, {0.0, 1.0});
  ASSERT_TRUE(pose);
  EXPECT_GT(std::abs(pose->x - 1.0), 0.2);
  paint(map, {-1.0, 1.1}, {3.0, 3.5}, -1);
  EXPECT_FALSE(standing_pose(map, {1.0, 1.0}, {0.0, 1.0}));
}

TEST(Standing, StaysPutWhileTheCurrentPoseIsStillGood)
{
  auto map = free_room();
  const Point tag{1.0, 1.0};
  paint(map, {0.8, 1.6}, {1.2, 2.0}, 100);
  const auto aside = standing_pose(map, tag, {0.0, 1.0});
  ASSERT_TRUE(aside);
  ASSERT_GT(std::abs(aside->x - 1.0), 0.1);

  // The obstacle was map noise: straight ahead is free again, but there is no reason to move.
  const auto kept = standing_pose(free_room(), tag, {0.0, 1.0}, {}, aside);
  ASSERT_TRUE(kept);
  EXPECT_NEAR(kept->x, aside->x, 1e-9);
  EXPECT_NEAR(kept->y, aside->y, 1e-9);

  // Blocked, or no longer in front of the sign: a new place.
  paint(map, {aside->x - 0.1, aside->y - 0.1}, {aside->x + 0.1, aside->y + 0.1}, 100);
  const auto blocked = standing_pose(map, tag, {0.0, 1.0}, {}, aside);
  EXPECT_TRUE(!blocked || std::hypot(blocked->x - aside->x, blocked->y - aside->y) > 0.1);
  const auto turned = standing_pose(free_room(), tag, {0.0, -1.0}, {}, aside);
  ASSERT_TRUE(turned);
  EXPECT_LT(turned->y, 1.0);
}

TEST(Standing, GoesStraightAheadOnceTheFloorThereIsKnown)
{
  // Read in passing: only a strip to the side of the sign is on the map.
  const Point tag{1.0, 1.0};
  auto map = free_room();
  paint(map, {-1.0, 1.55}, {1.4, 3.5}, -1);
  const auto side = standing_pose(map, tag, {0.0, 1.0});
  ASSERT_TRUE(side);
  ASSERT_GT(std::abs(side->x - 1.0), 0.5);
  const auto later = standing_pose(free_room(), tag, {0.0, 1.0}, {}, side);
  ASSERT_TRUE(later);
  EXPECT_NEAR(later->x, 1.0, 1e-9);
  EXPECT_NEAR(later->y, 1.8, 1e-9);
}

TEST(Standing, BeforeASquareItGoesStraightAheadAlsoFromALittleToTheSide)
{
  // Half a metre to the right of the piles, as chosen while exploring. Each box took 3 s longer to drive.
  rover_places::StandingParams params;
  params.pile_ahead = 0.55;
  params.pile_room = 0.95;
  const Point tag{1.0, 1.0};
  auto map = free_room();
  paint(map, {0.7, 2.2}, {3.5, 3.5}, -1);
  const auto side = standing_pose(map, tag, {0.0, 1.0}, params);
  ASSERT_TRUE(side);
  ASSERT_GT(std::abs(side->x - 1.0), 0.3);
  const auto later = standing_pose(free_room(), tag, {0.0, 1.0}, params, side);
  ASSERT_TRUE(later);
  EXPECT_NEAR(later->x, 1.0, 1e-9);
  // And from there not back again.
  const auto then = standing_pose(free_room(), tag, {0.0, 1.0}, params, later);
  EXPECT_NEAR(then->x, 1.0, 1e-9);
}

TEST(Standing, ComesNearerWhenThePlaceItFirstChoseWasFurtherBackThanUsual)
{
  // Read in passing, with the floor at the usual place not on the map yet: 0.4 m too far back.
  rover_places::StandingParams square;
  square.pile_ahead = 0.55;
  square.pile_room = 0.95;
  const Point tag{1.0, 1.0};
  const rover_places::StandingParams plain;
  for (const auto & [params, usual] : {std::pair{square, 1.5}, std::pair{plain, 0.8}}) {
    auto map = free_room();
    paint(map, {1.1, 1.0 + usual - 0.3}, {1.2, 1.0 + usual - 0.2}, -1);
    const auto first = standing_pose(map, tag, {0.0, 1.0}, params);
    ASSERT_TRUE(first);
    ASSERT_NEAR(first->x, 1.0, 1e-9);
    ASSERT_NEAR(first->y, 1.0 + 1.25 * usual, 1e-9);
    // As long as there is no room nearer by, it stays.
    EXPECT_NEAR(standing_pose(map, tag, {0.0, 1.0}, params, first)->y, first->y, 1e-9);
    const auto later = standing_pose(free_room(), tag, {0.0, 1.0}, params, first);
    ASSERT_TRUE(later);
    EXPECT_NEAR(later->x, 1.0, 1e-9);
    EXPECT_NEAR(later->y, 1.0 + usual, 1e-9);
    // The estimate of the sign shifts by a few centimetres: no reason to move.
    const Point shifted{1.0, 0.95};
    EXPECT_NEAR(standing_pose(free_room(), shifted, {0.0, 1.0}, params, later)->y, later->y, 1e-9);
  }
}

TEST(Standing, StopsBeforeThePileInFrontOfAnArea)
{
  // Beside the square, where it once saw the sign from: two boxes later there was no way to it.
  rover_places::StandingParams params;
  params.pile_ahead = 0.55;
  params.pile_room = 0.62;
  const Point tag{1.0, 1.0}, pile{1.0, 1.55};
  const auto from_pile = [&](const Pose2 & p) {return std::hypot(p.x - pile.x, p.y - pile.y);};
  const Pose2 beside{1.0 - 0.5, 1.5, 0.0};
  for (const auto & current : {std::optional<Pose2>{}, std::optional<Pose2>{beside}}) {
    const auto pose = standing_pose(free_room(), tag, {0.0, 1.0}, params, current);
    ASSERT_TRUE(pose);
    EXPECT_GE(from_pile(*pose), 0.62 - 1e-6);
    EXPECT_NEAR(pose->x, 1.0, 1e-9);
  }

  // No room anywhere else: better near the pile than not at all.
  auto map = free_room();
  paint(map, {-1.0, 2.15}, {3.5, 3.5}, 100);
  paint(map, {-1.0, 0.0}, {0.55, 3.5}, 100);
  paint(map, {1.45, 0.0}, {3.5, 3.5}, 100);
  const auto near = standing_pose(map, tag, {0.0, 1.0}, params);
  ASSERT_TRUE(near);
  EXPECT_LT(from_pile(*near), 0.62);
}

TEST(StandingPose, PilesOnTheMapDoNotHideTheirOwnSign)
{
  rover_places::StandingParams params;
  params.pile_ahead = 0.55;
  params.pile_room = 0.95;
  auto map = free_room();
  paint(map, {0.56, 1.11}, {1.44, 1.99}, 100);
  const auto pose = standing_pose(map, {1.0, 1.0}, {0.0, 1.0}, params);
  ASSERT_TRUE(pose);
  EXPECT_NEAR(pose->x, 1.0, 1e-9);
  EXPECT_NEAR(pose->y, 2.5, 0.01);
  // Something else on the way there does.
  paint(map, {0.9, 2.2}, {1.1, 2.3}, 100);
  const auto other = standing_pose(map, {1.0, 1.0}, {0.0, 1.0}, params);
  EXPECT_TRUE(!other || std::abs(other->x - 1.0) > 0.2);
}

TEST(Registry, KeepsTheLastStandingPoseWhileItIsBlocked)
{
  auto r = registry();
  auto map = free_room();
  feed(r, 1, 0.0, 6, 1.0, 1.0, 0.0);
  const auto before = named(r.places(&map), "area A");
  ASSERT_TRUE(before);
  paint(map, {1.0, -1.0}, {4.0, 3.0}, 100);
  const auto after = named(r.places(&map), "area A");
  ASSERT_TRUE(after);
  EXPECT_NEAR(after->pose.x, before->pose.x, 1e-9);
}

TEST(Registry, SavedNamesOverrideSigns)
{
  auto r = registry();
  const auto map = free_room();
  feed(r, 1, 0.0, 6, 1.0, 1.0, 0.0);
  r.set_place("area A", {-2.0, -2.0, 0.0}, Source::kVoice);
  const auto places = r.places(&map);
  ASSERT_EQ(places.size(), 1U);
  EXPECT_EQ(places[0].source, Source::kVoice);
  EXPECT_DOUBLE_EQ(places[0].pose.x, -2.0);
}

TEST(Anchor, RecoversARigidCorrection)
{
  const PoseGraph before{{0, {0, 0}}, {1, {1, 0}}, {2, {1, 1}}, {3, {9, 9}}};
  Anchor anchor;
  anchor.attach(before, {0.5, 0.5});
  const Rigid2 truth{0.1, {0.5, -0.3}};
  PoseGraph after;
  for (const auto & [id, p] : before) {
    after[id] = truth.apply(p);
  }
  const Rigid2 fix = anchor.correction(after);
  EXPECT_NEAR(fix.theta, 0.1, 1e-9);
  EXPECT_NEAR(fix.shift.x, 0.5, 1e-9);
  EXPECT_NEAR(fix.shift.y, -0.3, 1e-9);
  EXPECT_NEAR(anchor.correction({}).theta, 0.0, 1e-12);
}

TEST(Registry, PlacesFollowALoopClosure)
{
  auto r = registry();
  const auto map = free_room();
  r.set_place("home", {0.0, 0.0, 0.0}, Source::kStart);  // before the first graph
  PoseGraph graph{{0, {0, 0}}, {1, {1, 0}}, {2, {2, 0}}, {3, {2, 1}}};
  r.set_graph(graph);
  feed(r, 1, 0.0, 6, 1.0, 1.0, 0.0);
  const auto before = named(r.places(&map), "area A");
  ASSERT_TRUE(before);
  for (auto & [id, p] : graph) {
    p.y += 0.6;
  }
  r.set_graph(graph);
  const auto places = r.places(&map);
  EXPECT_NEAR(named(places, "area A")->pose.y, before->pose.y + 0.6, 1e-6);
  EXPECT_NEAR(named(places, "home")->pose.y, 0.6, 1e-6);
  EXPECT_NEAR(r.estimate(1)->tag.y, 1.6, 1e-6);
}

TEST(Registry, AfterDetachingPlacesStayDespiteReusedNodeNumbers)
{
  auto r = registry();
  const auto map = free_room();
  r.set_graph({{0, {0, 0}}, {1, {1, 0}}, {2, {2, 0}}});
  feed(r, 1, 0.0, 6, 1.0, 1.0, 0.0);
  const auto before = named(r.places(&map), "area A");
  ASSERT_TRUE(before);
  r.detach();
  // SLAM was set back: the same numbers now stand for somewhere else.
  r.set_graph({{0, {5, 5}}, {1, {6, 5}}, {2, {7, 5}}});
  const auto places = r.places(&map);
  EXPECT_NEAR(named(places, "area A")->pose.x, before->pose.x, 1e-6);
  EXPECT_NEAR(named(places, "area A")->pose.y, before->pose.y, 1e-6);
}

TEST(Dock, LiesInFrontOfEitherFaceTowardsTheOpenSide)
{
  // A sign out of a wall on its west side, seen from the north and from the south.
  const Point tag{1.0, 2.0};
  const auto north = dock_pose(tag, {0.0, 1.0}, {1.4, 2.7}, {0.9, 0.35});
  EXPECT_NEAR(north.x, 1.35, 1e-9);
  EXPECT_NEAR(north.y, 2.9, 1e-9);
  EXPECT_NEAR(north.yaw, -M_PI_2, 1e-9);
  const auto south = dock_pose(tag, {0.0, -1.0}, {1.4, 1.3}, {0.9, 0.35});
  EXPECT_NEAR(south.x, 1.35, 1e-9);
  EXPECT_NEAR(south.y, 1.1, 1e-9);
  EXPECT_NEAR(south.yaw, M_PI_2, 1e-9);
}

TEST(Registry, KnowsTheDockOnceThereIsFreeSpaceAtTheSign)
{
  auto r = registry();
  feed(r, 1, 0.0, 6, 1.0, 1.0, M_PI_2);
  EXPECT_FALSE(r.dock(1));  // no map, so no side to stand on
  auto map = free_room();
  paint(map, {-5.0, 1.0}, {0.75, 4.0}, 100);  // a wall to the west
  ASSERT_EQ(r.places(&map).size(), 1U);
  const auto dock = r.dock(1);
  ASSERT_TRUE(dock);
  EXPECT_NEAR(dock->x, 1.35, 1e-6);
  EXPECT_NEAR(dock->y, 1.9, 1e-6);
  EXPECT_FALSE(r.dock(2));
  EXPECT_FALSE(r.dock(-1));
}

TEST(Registry, RefinesTheDockWithTheCurrentViewOfTheSameFace)
{
  auto r = registry();
  auto map = free_room();
  paint(map, {-5.0, 1.0}, {0.75, 4.0}, 100);
  feed(r, 1, 0.0, 6, 1.0, 1.0, M_PI_2);
  std::ignore = r.places(&map);  // chooses the face
  // The view is 5 cm off and turned by 0.1 rad: the position counts, the angle does not.
  const auto refined = r.dock(1, view(100.0, 1.05, 1.0, M_PI_2 + 0.1));
  ASSERT_TRUE(refined);
  EXPECT_NEAR(refined->x, 1.40, 1e-6);
  EXPECT_NEAR(refined->yaw, -M_PI_2, 1e-6);
  EXPECT_FALSE(r.dock(1, view(101.0, 1.0, 1.0, -M_PI_2)));  // the other face
}

TEST(Registry, ASavedPlaceDoesNotHideTheDock)
{
  auto r = registry();
  const auto map = free_room();
  r.set_place("area A", {-2.0, -2.0, 0.0}, Source::kVoice);
  feed(r, 1, 0.0, 6, 1.0, 1.0, 0.0);
  EXPECT_EQ(r.places(&map).size(), 1U);
  EXPECT_TRUE(r.dock(1));
}
