#include <gtest/gtest.h>

#include <chrono>
#include <iostream>
#include <string>
#include <vector>

#include "rover_explore/planner.hpp"

using rover_explore::CameraModel;
using rover_explore::Coverage;
using rover_explore::Goal;
using rover_explore::Face;
using rover_explore::Grid;
using rover_explore::Other;
using rover_explore::Planner;
using rover_explore::PlannerParams;
using rover_explore::Point;
using rover_explore::Pose2;
using rover_explore::ProgressMonitor;
using rover_explore::Reachability;

namespace
{

/// A grid of `w` x `h` cells of 0.1 m, all free, with the origin at (0, 0).
Grid room(int w, int h, int8_t fill = 0)
{
  return {w, h, 0.1, {0.0, 0.0},
    std::vector<int8_t>(static_cast<std::size_t>(w * h), fill)};
}

void paint(Grid & grid, int x0, int y0, int x1, int y1, int8_t value)
{
  grid.patch(
    {x0, y0}, x1 - x0, y1 - y0,
    std::vector<int8_t>(static_cast<std::size_t>((x1 - x0) * (y1 - y0)), value));
}

/// Walled room whose right part is unexplored.
Grid half_explored()
{
  Grid g = room(60, 40);
  paint(g, 0, 0, 60, 1, 100);
  paint(g, 0, 39, 60, 40, 100);
  paint(g, 0, 0, 1, 40, 100);
  paint(g, 40, 1, 60, 39, -1);
  return g;
}

}  // namespace

TEST(Frontiers, FindsTheBoundaryWithTheUnknown)
{
  const auto frontiers = rover_explore::find_frontiers(half_explored(), 0.5);
  ASSERT_EQ(frontiers.size(), 1U);
  EXPECT_NEAR(frontiers[0].target.x, 3.95, 0.01);
  EXPECT_NEAR(frontiers[0].length, 3.8, 0.11);
  EXPECT_NEAR(frontiers[0].heading, 0.0, 0.05);
}

TEST(Frontiers, IgnoresShortOnesAndEnclosedRooms)
{
  Grid g = room(30, 30);
  EXPECT_TRUE(rover_explore::find_frontiers(g, 0.5).empty());
  paint(g, 10, 10, 12, 12, -1);
  EXPECT_TRUE(rover_explore::find_frontiers(g, 1.5).empty());
  EXPECT_EQ(rover_explore::find_frontiers(g, 0.5).size(), 1U);
}

TEST(Frontiers, SeparatesDisconnectedClusters)
{
  Grid g = room(40, 20);
  paint(g, 0, 0, 5, 20, -1);
  paint(g, 35, 0, 40, 20, -1);
  EXPECT_EQ(rover_explore::find_frontiers(g, 0.5).size(), 2U);
}

TEST(Frontiers, CutsUpALongBoundarySoOneFailedTargetDoesNotWriteItAllOff)
{
  Grid g = room(200, 200);
  paint(g, 0, 0, 200, 200, -1);
  paint(g, 40, 40, 160, 160, 0);  // a 6 m square of known floor, unknown all round
  const auto frontiers = rover_explore::find_frontiers(g, 0.5);
  ASSERT_GE(frontiers.size(), 4U);
  PlannerParams params;
  params.inspect_with_camera = false;
  Planner planner(params);
  const auto first = planner.plan(g, nullptr, {5.0, 5.0, 0.0});
  ASSERT_TRUE(first);
  planner.blacklist(first->target);
  EXPECT_TRUE(planner.plan(g, nullptr, {5.0, 5.0, 0.0}));
}

TEST(Reachability, GoesRoundWallsAndRespectsTheCostmap)
{
  Grid g = room(30, 30);
  paint(g, 15, 0, 16, 25, 100);
  const Reachability round(g, nullptr, {0.55, 0.55});
  const auto d = round.distance_to({25, 5});
  ASSERT_TRUE(d);
  EXPECT_GT(*d, 4.0);

  Grid costmap = room(30, 30);
  paint(costmap, 15, 25, 16, 30, 99);  // close the gap
  const Reachability blocked(g, &costmap, {0.55, 0.55});
  EXPECT_FALSE(blocked.distance_to({25, 5}));
  EXPECT_FALSE(blocked.nearest({2.55, 0.55}, 0.3));
}

TEST(Reachability, StartsNextToAnOccupiedStartCell)
{
  Grid g = room(20, 20);
  paint(g, 5, 5, 6, 6, 100);
  const Reachability reach(g, nullptr, {0.55, 0.55});
  EXPECT_TRUE(reach.distance_to({15, 15}));
}

TEST(Planner, DrivesToTheFrontierFacingTheUnknown)
{
  Planner planner;
  const Grid g = half_explored();
  const auto goal = planner.plan(g, nullptr, {1.0, 2.0, 0.0});
  ASSERT_TRUE(goal);
  EXPECT_EQ(goal->kind, Goal::Kind::kFrontier);
  EXPECT_NEAR(goal->pose.x, 3.95, 0.01);
  EXPECT_NEAR(goal->pose.yaw, 0.0, 0.05);
  EXPECT_EQ(planner.frontier_count(), 1U);
}

TEST(Planner, ReadsTheWallAtHandBeforeDrivingFarForTheUnknown)
{
  Grid g = room(300, 40);
  paint(g, 0, 0, 300, 1, 100);
  paint(g, 0, 39, 300, 40, 100);
  paint(g, 0, 0, 1, 40, 100);
  paint(g, 295, 1, 300, 39, -1);  // a little unknown, 28 m away
  Planner planner;
  const auto goal = planner.plan(g, nullptr, {1.0, 2.0, 0.0});
  ASSERT_TRUE(goal);
  EXPECT_EQ(goal->kind, Goal::Kind::kViewpoint);
}

TEST(Planner, PrefersTheNearerOfTwoEqualFrontiers)
{
  Grid g = room(100, 20);
  paint(g, 0, 0, 5, 20, -1);
  paint(g, 95, 0, 100, 20, -1);
  Planner planner;
  const auto goal = planner.plan(g, nullptr, {2.0, 1.0, 0.0});
  ASSERT_TRUE(goal);
  EXPECT_LT(goal->pose.x, 2.0);
}

TEST(Planner, BlacklistedFrontierIsSkipped)
{
  PlannerParams params;
  params.inspect_with_camera = false;
  Planner planner(params);
  const Grid g = half_explored();
  const auto goal = planner.plan(g, nullptr, {1.0, 2.0, 0.0});
  ASSERT_TRUE(goal);
  planner.blacklist(goal->target);
  EXPECT_FALSE(planner.plan(g, nullptr, {1.0, 2.0, 0.0}));
  planner.clear_blacklist();
  EXPECT_TRUE(planner.plan(g, nullptr, {1.0, 2.0, 0.0}));
}

TEST(Planner, FrontierThatDisappearsIsNoLongerUseful)
{
  Planner planner;
  Grid g = half_explored();
  const auto goal = planner.plan(g, nullptr, {1.0, 2.0, 0.0});
  ASSERT_TRUE(goal);
  EXPECT_TRUE(planner.still_useful(*goal, g));
  paint(g, 40, 1, 60, 39, 0);
  paint(g, 59, 0, 60, 40, 100);
  EXPECT_FALSE(planner.still_useful(*goal, g));
}

using rover_explore::Cell;
using rover_explore::Face;

/// The face of the cell holding `p` that looks along -x or +x.
Face face_x(const Grid & grid, Point p, int normal = -1)
{
  return {grid.centre(grid.cell(p)), Cell{normal, 0}};
}

TEST(Coverage, SeesOnlyInsideTheFieldOfViewAndNotThroughWalls)
{
  Grid g = room(80, 80);
  paint(g, 50, 0, 51, 80, 100);
  paint(g, 65, 0, 66, 80, 100);
  paint(g, 5, 0, 6, 80, 100);
  Coverage coverage;
  coverage.observe(g, {2.0, 4.0, 0.0}, CameraModel{1.4, 5.0, 1.05});
  EXPECT_TRUE(coverage.seen(face_x(g, {5.05, 4.0})));
  EXPECT_FALSE(coverage.seen(face_x(g, {0.55, 4.0}, 1)));  // behind
  EXPECT_FALSE(coverage.seen(face_x(g, {5.05, 7.5})));     // beside
  EXPECT_FALSE(coverage.seen(face_x(g, {6.55, 4.0})));     // behind the wall
}

TEST(Coverage, AGrazingViewDoesNotReadAFace)
{
  Grid g = room(80, 80);
  paint(g, 0, 50, 80, 51, 100);  // a wall along x, above the camera
  const CameraModel model{1.4, 5.0, 1.05};
  const Face near{g.centre(g.cell({2.0, 5.05})), Cell{0, -1}};
  const Face far{g.centre(g.cell({5.5, 5.05})), Cell{0, -1}};
  Coverage along;
  along.observe(g, {2.0, 4.2, 0.0}, model);  // looking along the wall: more than 60 degrees off
  EXPECT_FALSE(along.seen(far));
  Coverage facing;
  facing.observe(g, {2.0, 3.0, M_PI / 2.0}, model);
  EXPECT_TRUE(facing.seen(near));
}

/// A blade sign too thin to be in the map must still be read while the wall is inspected.
constexpr double kUnreadWidth = 0.3;  // as in explorer.yaml

/// The parameter is where on the wall the sign hangs.
class BladeSign : public testing::TestWithParam<double> {};
INSTANTIATE_TEST_SUITE_P(AlongTheWall, BladeSign, testing::Range(1.05, 7.0, 0.3));

TEST_P(BladeSign, IsReadAlthoughItIsMissingFromTheMap)
{
  Grid g = room(80, 80);
  paint(g, 79, 0, 80, 80, 100);  // the wall it hangs on
  PlannerParams params;
  params.camera = CameraModel{1.4, 3.0, 1.0, 0.55};
  params.min_unread_width = kUnreadWidth;
  Planner planner(params);
  const Point blade{7.7, GetParam()};  // faces look along -y and +y
  const auto reads = [&](Pose2 camera) {
      const double range = rover_explore::distance(camera.point(), blade);
      const double bearing = std::atan2(blade.y - camera.y, blade.x - camera.x);
      return range <= 3.2 && std::abs(rover_explore::wrap(bearing - camera.yaw)) <= 0.7 &&
             std::abs(std::sin(bearing)) >= std::cos(1.05);
    };
  Pose2 robot{5.5, 4.05, 0.0};  // square in front of the wall, the sign edge-on
  planner.observe(g, robot);
  bool read = reads(robot);
  int visits = 0;
  while (const auto goal = planner.plan(g, nullptr, robot)) {
    robot = goal->pose;
    planner.observe(g, robot);
    read = read || reads(robot);
    ASSERT_LT(++visits, 60) << "inspection does not terminate";
  }
  EXPECT_TRUE(read);
}

TEST(Coverage, MeasuresHowWideAnUnreadStretchIs)
{
  Grid g = room(60, 40);
  paint(g, 0, 0, 60, 1, 100);   // a long wall
  paint(g, 20, 20, 22, 21, 100);  // something 0.2 m wide
  CameraModel model;
  Coverage coverage(0.2);
  const rover_explore::Face wall{g.centre({30, 0}), {0, 1}};
  EXPECT_NEAR(coverage.unread_width(g, wall, 1.0), 1.0, 1e-6);
  EXPECT_NEAR(coverage.unread_width(g, {g.centre({20, 20}), {0, 1}}, 1.0), 0.2, 1e-6);

  // Read from both sides, except for what a pillar next to the wall hides: too narrow for a sign.
  paint(g, 29, 3, 31, 5, 100);
  coverage.observe(g, {1.2, 1.5, -0.4}, model);
  coverage.observe(g, {4.8, 1.5, -M_PI + 0.4}, model);
  ASSERT_TRUE(coverage.seen({g.centre({25, 0}), {0, 1}}));
  ASSERT_TRUE(coverage.seen({g.centre({34, 0}), {0, 1}}));
  int unread = 0;
  for (int x = 25; x < 35; ++x) {
    const rover_explore::Face face{g.centre({x, 0}), {0, 1}};
    if (coverage.seen(face)) {continue;}
    ++unread;
    EXPECT_LE(coverage.unread_width(g, face, 1.0), 0.1 * 9);
  }
  // The stretch as a whole has one width, wherever it is measured.
  for (int x = 25; x < 35; ++x) {
    const rover_explore::Face face{g.centre({x, 0}), {0, 1}};
    if (!coverage.seen(face)) {
      EXPECT_NEAR(coverage.unread_width(g, face, 1.0), 0.1 * unread, 1e-6);
    }
  }
}

TEST(Planner, DoesNotDriveForGapsThatNoSignFitsInto)
{
  Grid g = room(60, 40);
  // Crumbs: single posts 0.2 m wide, more than min_view_gain together. No walls, no frontiers.
  for (int x = 10; x < 50; x += 6) {
    paint(g, x, 30, x + 2, 32, 100);
  }
  PlannerParams params;
  EXPECT_TRUE(Planner(params).plan(g, nullptr, {3.0, 1.0, 0.0}));
  params.min_unread_width = 0.3;
  EXPECT_FALSE(Planner(params).plan(g, nullptr, {3.0, 1.0, 0.0}));
  paint(g, 28, 30, 32, 31, 100);  // 0.4 m: that could be one
  const auto goal = Planner(params).plan(g, nullptr, {3.0, 1.0, 0.0});
  ASSERT_TRUE(goal);
  EXPECT_NEAR(goal->pose.x, 3.0, 1.8);
}

TEST(Planner, FinishesTheLastBitAtHandBeforeTheLongWallFarAway)
{
  Grid g = room(140, 40);
  paint(g, 139, 0, 140, 40, 100);  // 4 m of wall, 9 m away
  paint(g, 30, 39, 35, 40, 100);   // 0.5 m of something, 2 m away
  PlannerParams params;
  const Pose2 robot{4.0, 2.0, 0.0};
  const auto far = Planner(params).plan(g, nullptr, robot);
  ASSERT_TRUE(far);
  EXPECT_GT(far->pose.x, 9.0);
  params.max_value = 1.0;
  const auto near = Planner(params).plan(g, nullptr, robot);
  ASSERT_TRUE(near);
  EXPECT_LT(near->pose.x, 6.5);
}

TEST(Coverage, AWallThatSlamMovesStaysRead)
{
  // Whatever the offset of the wall to the lattice that remembers it.
  for (int x = 40; x < 48; ++x) {
    Coverage tolerant(0.2, 0.2);
    Grid g = room(100, 60);
    paint(g, x, 0, x + 1, 60, 100);
    for (double y = 0.5; y < 6.0; y += 0.5) {
      tolerant.observe(g, {2.0, y, 0.0}, CameraModel{1.92, 3.0, 1.0});
    }
    for (int moved = x - 2; moved <= x + 2; ++moved) {
      const double unread =
        tolerant.unread_width(g, {{moved * 0.1, 3.0}, {-1, 0}}, 1.0);
      EXPECT_LT(unread, 0.15) << "wall at " << x << " now at " << moved;
    }
    const Coverage & read = tolerant;
    EXPECT_FALSE(read.seen({{x * 0.1 + 0.6, 3.0}, {-1, 0}})) << "another wall";
    EXPECT_FALSE(read.seen({{x * 0.1, 3.0}, {1, 0}})) << "the back of the wall";
  }
}

TEST(Planner, FinishesTheRegionBeforeTheBetterGoalFarAway)
{
  Grid g = room(140, 40);
  paint(g, 139, 0, 140, 40, 100);  // 4 m of wall, 9 m away
  paint(g, 30, 39, 35, 40, 100);   // 0.5 m of something, 2 m away
  PlannerParams params;
  const Pose2 robot{4.0, 2.0, 0.0};
  const auto better = Planner(params).plan(g, nullptr, robot);
  ASSERT_TRUE(better);
  EXPECT_GT(better->pose.x, 9.0);
  params.region = 5.0;
  const auto nearer = Planner(params).plan(g, nullptr, robot);
  ASSERT_TRUE(nearer);
  EXPECT_LT(nearer->pose.x, 6.5);
  paint(g, 30, 39, 35, 40, 0);  // done here: on to the next region
  const auto next = Planner(params).plan(g, nullptr, robot);
  ASSERT_TRUE(next);
  EXPECT_GT(next->pose.x, 9.0);
}

TEST(Planner, LeavesTheRestWhenItIsNotWorthTheWay)
{
  Grid g = room(300, 40);
  paint(g, 290, 39, 295, 40, 100);  // 0.5 m of something, 25 m away
  PlannerParams params;
  params.way_per_metre = 25.0;
  const Pose2 far{2.0, 2.0, 0.0};
  EXPECT_FALSE(Planner(params).plan(g, nullptr, far, false));
  EXPECT_TRUE(Planner(params).plan(g, nullptr, far, true)) << "somebody looks for a place";
  EXPECT_TRUE(Planner(params).plan(g, nullptr, {24.0, 2.0, 0.0}, false)) << "close by";
  paint(g, 299, 5, 300, 35, -1);  // the map goes on there
  const auto frontier = Planner(params).plan(g, nullptr, far, false);
  ASSERT_TRUE(frontier) << "unknown floor is always worth it";
  EXPECT_EQ(frontier->kind, Goal::Kind::kFrontier);
}

TEST(Planner, LeavesACornerTheRobotDoesNotFitInto)
{
  Grid g = room(300, 40);
  paint(g, 299, 14, 300, 20, -1);  // 0.6 m of unknown floor, 28 m away
  PlannerParams params;
  params.way_per_metre = 25.0;
  params.passage = 0.9;
  const Pose2 far{2.0, 2.0, 0.0};
  EXPECT_FALSE(Planner(params).plan(g, nullptr, far, false));
  EXPECT_TRUE(Planner(params).plan(g, nullptr, far, true)) << "somebody looks for a place";
  EXPECT_TRUE(Planner(params).plan(g, nullptr, {24.0, 2.0, 0.0}, false)) << "close by";
  paint(g, 299, 10, 300, 24, -1);
  EXPECT_TRUE(Planner(params).plan(g, nullptr, far, false)) << "wide enough to drive through";
}

TEST(Planner, DrivesInStagesToWhatNav2CannotPlanTo)
{
  Grid g = room(400, 40);
  paint(g, 399, 0, 400, 40, 100);  // a wall 38 m away
  paint(g, 200, 0, 202, 30, 100);  // round the end of another one
  Planner planner{PlannerParams{}};
  const Pose2 robot{2.0, 2.0, 0.0};
  planner.observe(g, robot);
  for (double x = 17.0; x < 24.0; x += 0.5) {  // the other one is read
    for (double y = 0.5; y < 4.0; y += 0.5) {
      planner.observe(g, {x, y, 0.0});
      planner.observe(g, {x, y, M_PI});
      planner.observe(g, {x, y, -M_PI_2});
    }
  }
  const auto direct = planner.plan(g, nullptr, robot);
  ASSERT_TRUE(direct);
  EXPECT_GT(direct->pose.x, 35.0);
  EXPECT_FALSE(direct->stage) << "nothing known about a window";

  const auto window = [](double x) {return Grid(500, 500, 0.1, {x - 25.0, -23.0}, {});};
  const Grid here = window(2.0);
  const auto far = planner.plan(g, &here, robot);
  ASSERT_TRUE(far && far->stage);
  EXPECT_NEAR(far->pose.x, direct->pose.x, 1e-6) << "the goal stays the same";
  EXPECT_NEAR(far->stage->x, 22.0, 0.2) << "20 m on, 5 m inside the window";
  EXPECT_TRUE(g.free(g.cell(far->stage->point())));
  EXPECT_LT(std::abs(far->stage->yaw), M_PI_2) << "looking along the way";

  const Grid there = window(22.0);
  const auto near = planner.plan(g, &there, {22.0, 2.0, 0.0});
  ASSERT_TRUE(near);
  EXPECT_FALSE(near->stage) << "within the window now";
}

TEST(Planner, LooksRoundOnlyWhereThereIsSomethingUnreadCloseBy)
{
  Grid g = room(140, 100);
  paint(g, 0, 0, 1, 100, 100);  // a wall in the west
  Planner planner;
  EXPECT_TRUE(planner.worth_looking_round(g, {2.0, 5.0}));
  EXPECT_FALSE(planner.worth_looking_round(g, {8.0, 5.0}));
  for (double yaw = -3.0; yaw < 3.0; yaw += 1.0) {
    planner.observe(g, {2.0, 5.0, yaw});
  }
  EXPECT_FALSE(planner.worth_looking_round(g, {2.0, 5.0}));

  // Before the robot has moved, SLAM knows next to nothing: the map cannot say what is around.
  Grid first = room(140, 100);
  paint(first, 0, 0, 140, 100, -1);
  paint(first, 75, 45, 85, 55, 0);
  EXPECT_TRUE(planner.worth_looking_round(first, {8.0, 5.0}));

  // A sign on a post straight behind the robot, whose wall coverage wants to see at an angle.
  Grid hall = room(140, 40);
  paint(hall, 50, 18, 52, 23, 100);
  PlannerParams params;
  params.camera = CameraModel{1.92, 3.0, 1.0, 0.55};
  EXPECT_TRUE(Planner(params).worth_looking_round(hall, {7.4, 2.05}));
}

TEST(Planner, SaysWhenTheRobotIsBoxedIn)
{
  Grid g = room(60, 60);
  paint(g, 20, 20, 40, 40, 100);
  Planner planner;
  EXPECT_FALSE(planner.plan(g, nullptr, {3.0, 3.0, 0.0}));
  EXPECT_TRUE(planner.stuck());
  EXPECT_TRUE(planner.plan(g, nullptr, {1.0, 1.0, 0.0}));
  EXPECT_FALSE(planner.stuck());
}

TEST(Coverage, IgnoresReadingsOutOfRangeAndLoneCells)
{
  Grid g = room(80, 80);
  paint(g, 70, 0, 71, 80, 100);
  paint(g, 40, 40, 41, 41, 100);
  Coverage coverage;
  coverage.observe(g, {2.0, 4.05, 0.0}, CameraModel{1.4, 3.0, 1.05});
  EXPECT_EQ(coverage.size(), 0U);
}

/// A sign sticking out of a wall is read from along the wall, not from in front of it.
TEST_P(BladeSign, IsLookedAtFromBothSidesWhenMapped)
{
  const int row = static_cast<int>(GetParam() * 10.0);
  Grid g = room(80, 80);
  paint(g, 79, 0, 80, 80, 100);  // wall on the right
  paint(g, 75, row, 79, row + 1, 100);  // blade sticking out of it
  const CameraModel model{1.4, 3.0, 1.0};
  PlannerParams params;
  params.camera = model;
  params.min_unread_width = kUnreadWidth;
  Planner planner(params);
  const Face below{g.centre({76, row}), Cell{0, -1}};
  const Face above{g.centre({76, row}), Cell{0, 1}};
  Pose2 robot{5.5, 4.05, 0.0};  // square in front of the wall, edge-on to the sign
  planner.observe(g, robot);
  int visits = 0;
  while (const auto goal = planner.plan(g, nullptr, robot)) {
    robot = goal->pose;
    planner.observe(g, robot);
    ASSERT_LT(++visits, 60) << "inspection does not terminate";
  }
  EXPECT_TRUE(planner.coverage().seen(below));
  EXPECT_TRUE(planner.coverage().seen(above));
}

TEST(Planner, InspectsUnseenSpaceAndFinishesWhenAllIsSeen)
{
  Grid g = room(60, 60);
  paint(g, 0, 0, 60, 1, 100);
  paint(g, 0, 59, 60, 60, 100);
  paint(g, 0, 0, 1, 60, 100);
  paint(g, 59, 0, 60, 60, 100);
  Planner planner;
  Pose2 robot{3.0, 3.0, 0.0};
  planner.observe(g, robot);
  const std::size_t first = planner.coverage().size();
  int visits = 0;
  while (const auto goal = planner.plan(g, nullptr, robot)) {
    ASSERT_EQ(goal->kind, Goal::Kind::kViewpoint);
    EXPECT_TRUE(planner.still_useful(*goal, g));
    robot = goal->pose;
    planner.observe(g, robot);
    EXPECT_FALSE(planner.still_useful(*goal, g));
    ASSERT_LT(++visits, 40) << "inspection does not terminate";
  }
  EXPECT_GT(visits, 1);
  EXPECT_GT(planner.coverage().size(), 3 * first);
}

/// A corridor 16 m long, fully mapped: only its walls are left to read.
Grid corridor()
{
  Grid g = room(160, 22);
  paint(g, 0, 0, 160, 1, 100);
  paint(g, 0, 21, 160, 22, 100);
  paint(g, 0, 0, 1, 22, 100);
  paint(g, 159, 0, 160, 22, 100);
  return g;
}

PlannerParams reading_on_the_way()
{
  PlannerParams params;
  params.max_value = 4.0;
  params.arrival_weight = 1.0;
  params.leave = 0.15;
  params.read_on_the_way = true;
  return params;
}

TEST(Planner, FollowsAWallInsteadOfStoppingToLookAtPiecesOfIt)
{
  const Grid g = corridor();
  const Pose2 robot{1.0, 1.1, 0.0};
  PlannerParams params = reading_on_the_way();
  const auto along = Planner(params).plan(g, nullptr, robot);
  ASSERT_TRUE(along);
  EXPECT_NEAR(along->pose.yaw, 0.0, 0.35);  // no turn at its end
  EXPECT_FALSE(along->faces.empty());
  params.read_on_the_way = false;
  const auto alone = Planner(params).plan(g, nullptr, robot);
  ASSERT_TRUE(alone);
  EXPECT_TRUE(alone->faces.empty());
  EXPECT_GT(along->gain, alone->gain);  // the way counts as well
}

TEST(Planner, AGoalIsDoneOnceItsWallsWereReadOnTheWay)
{
  const Grid g = corridor();
  Planner planner(reading_on_the_way());
  const auto goal = planner.plan(g, nullptr, {1.0, 1.1, 0.0});
  ASSERT_TRUE(goal);
  EXPECT_TRUE(planner.still_useful(*goal, g));
  for (double x = 1.0; x < goal->pose.x; x += 0.1) {
    planner.observe(g, {x, 1.1, 0.0});
                                                                                      }
  planner.observe(g, goal->pose);
  EXPECT_FALSE(planner.still_useful(*goal, g));
}

TEST(Planner, AWallMovedByACellIsStillToBeReadButNotAPersonWhoLeft)
{
  Planner planner(reading_on_the_way());
  const auto goal = planner.plan(corridor(), nullptr, {1.0, 1.1, 0.0});
  ASSERT_TRUE(goal);
  Grid moved = room(160, 22);
  paint(moved, 0, 1, 160, 2, 100);
  paint(moved, 0, 20, 160, 21, 100);
  EXPECT_TRUE(planner.still_useful(*goal, moved));
  EXPECT_FALSE(planner.still_useful(*goal, room(160, 22)));
}

TEST(Planner, ChangesOnTheWayOnlyToAClearlyBetterGoal)
{
  const Grid g = corridor();
  const Pose2 robot{8.0, 1.1, 0.0};
  Planner planner(reading_on_the_way());
  const auto goal = planner.plan(g, nullptr, robot);
  ASSERT_TRUE(goal);
  EXPECT_FALSE(planner.better(g, nullptr, robot, *goal));  // it was the best a moment ago
  Goal poor = *goal;
  poor.pose = {15.0, 1.1, 0.0};
  for (double x = 8.0; x < 15.5; x += 0.1) {
    planner.observe(g, {x, 1.1, 0.0});
    planner.observe(g, {x, 1.1, 1.0});
    planner.observe(g, {x, 1.1, -1.0});
  }
  const auto other = planner.better(g, nullptr, robot, poor);
  ASSERT_TRUE(other);
  EXPECT_LT(other->pose.x, 8.0);  // all is read ahead
  Planner plain{PlannerParams{}};
  EXPECT_FALSE(plain.better(g, nullptr, robot, poor));
}

namespace
{

/// A walled hall of 40 x 6 m, unknown at both ends: two frontiers, at x = 5 and x = 35.
Grid two_ends()
{
  Grid g = room(400, 60);
  paint(g, 0, 0, 400, 1, 100);
  paint(g, 0, 59, 400, 60, 100);
  paint(g, 0, 1, 50, 59, -1);
  paint(g, 350, 1, 400, 59, -1);
  return g;
}

Planner only_frontiers()
{
  PlannerParams p;
  p.inspect_with_camera = false;
  return Planner(p);
}

}  // namespace

TEST(Sharing, TwoRobotsThatWantTheSameGoTwoWays)
{
  const Grid g = two_ends();
  Planner planner = only_frontiers();
  const Pose2 robot{17.0, 3.0, 0.0};
  ASSERT_LT(planner.plan(g, nullptr, robot)->target.x, 6.0);
  // Another one, nearer to that end, is driving there.
  planner.set_others({Other{{14.0, 3.0}, Point{5.0, 3.0}, false}});
  const auto goal = planner.plan(g, nullptr, robot);
  ASSERT_TRUE(goal);
  EXPECT_GT(goal->target.x, 34.0);
  EXPECT_TRUE(planner.claimed());
}

TEST(Sharing, TheNearerOneKeepsTheGoalBothWant)
{
  const Grid g = two_ends();
  Planner near = only_frontiers();
  Planner far = only_frontiers();
  const Pose2 a{15.0, 3.0, 0.0};
  const Pose2 b{18.0, 3.0, 0.0};
  const auto first = near.plan(g, nullptr, a);
  const auto second = far.plan(g, nullptr, b);
  ASSERT_TRUE(first && second);
  ASSERT_LT(second->target.x, 6.0) << "both want the same";
  near.set_others({Other{b.point(), second->target, false}});
  far.set_others({Other{a.point(), first->target, true}});
  EXPECT_FALSE(near.better(g, nullptr, a, *first));
  const auto other = far.better(g, nullptr, b, *second);
  ASSERT_TRUE(other);
  EXPECT_GT(other->target.x, 34.0);
}

TEST(Sharing, AtTheSameDistanceExactlyOneGives)
{
  const Grid g = two_ends();
  const Pose2 a{15.0, 2.0, 0.0};
  Planner one = only_frontiers();
  Planner two = only_frontiers();
  const auto goal = one.plan(g, nullptr, a);
  ASSERT_TRUE(goal);
  one.set_others({Other{a.point(), goal->target, false}});
  two.set_others({Other{a.point(), goal->target, true}});
  EXPECT_FALSE(one.better(g, nullptr, a, *goal));
  EXPECT_TRUE(two.better(g, nullptr, a, *goal));
}

TEST(Sharing, ARobotWithoutAGoalLeavesWhatIsNearerToAnotherForLater)
{
  const Grid g = two_ends();
  Planner planner = only_frontiers();
  const Pose2 robot{19.0, 3.0, M_PI};
  ASSERT_LT(planner.plan(g, nullptr, robot)->target.x, 6.0);
  planner.set_others({Other{{8.0, 3.0}, {}, false}});
  EXPECT_GT(planner.plan(g, nullptr, robot)->target.x, 34.0);
}

TEST(Sharing, ThreeRobotsAndTheLastEndIsAnotherOnesWay)
{
  const Grid g = two_ends();
  Planner planner = only_frontiers();
  const Pose2 robot{20.0, 3.0, 0.0};
  const Other left{{12.0, 3.0}, Point{5.0, 3.0}, true};
  const Other right{{30.0, 3.0}, Point{35.0, 3.0}, false};
  planner.set_others({left, right});
  EXPECT_FALSE(planner.plan(g, nullptr, robot));
  EXPECT_TRUE(planner.claimed()) << "so it has to wait, it is not done";
  // One of them falls silent: what it wanted is free.
  planner.set_others({left});
  const auto goal = planner.plan(g, nullptr, robot);
  ASSERT_TRUE(goal);
  EXPECT_GT(goal->target.x, 34.0);
}

TEST(Sharing, TwoRobotsWithoutAGoalNeverLeaveOneToEachOther)
{
  // Both wait: neither has a goal. However near the other one is, what is open has to be a goal for
  // each of them, or both would wait for ever.
  const Grid g = two_ends();
  for (double x = 8.0; x < 33.0; x += 4.0) {
    const Pose2 a{x, 2.0, 0.0};
    for (const Pose2 & b : {Pose2{5.5, 4.0, 0.0}, Pose2{34.5, 4.0, 0.0}, Pose2{x, 3.0, 0.0}}) {
      Planner one = only_frontiers();
      Planner two = only_frontiers();
      one.set_others({Other{b.point(), {}, false}});
      two.set_others({Other{a.point(), {}, true}});
      EXPECT_TRUE(one.plan(g, nullptr, a));
      EXPECT_TRUE(two.plan(g, nullptr, b));
      EXPECT_FALSE(one.claimed() || two.claimed());
    }
  }
}

TEST(Sharing, NobodyLooksAgainWhereAnotherHasLookedOrFailed)
{
  Grid g = room(60, 40);
  paint(g, 0, 0, 60, 1, 100);
  paint(g, 0, 39, 60, 40, 100);
  paint(g, 0, 0, 1, 40, 100);
  paint(g, 59, 0, 60, 40, 100);
  Planner first;
  Planner second;
  for (int i = 0; i < 200 && first.plan(g, nullptr, {3.0, 2.0, 0.0}); ++i) {
    const auto goal = first.plan(g, nullptr, {3.0, 2.0, 0.0});
    first.observe(g, goal->pose);
    first.blacklist(goal->target);
  }
  ASSERT_TRUE(second.plan(g, nullptr, {3.0, 2.0, 0.0}));
  second.hear("robot_1", first.coverage().faces(), first.given_up());
  EXPECT_FALSE(second.plan(g, nullptr, {3.0, 2.0, 0.0}));
  EXPECT_TRUE(second.coverage().faces().empty()) << "it passes on only what it has read itself";
  second.hear("robot_1", {}, {});
  EXPECT_TRUE(second.plan(g, nullptr, {3.0, 2.0, 0.0}));
}

TEST(Progress, StallsOnlyWithoutMotionOrRotation)
{
  ProgressMonitor monitor(10.0);
  monitor.reset({0.0, 0.0, 0.0}, 0.0);
  EXPECT_FALSE(monitor.stalled({0.1, 0.0, 0.0}, 9.0));
  EXPECT_FALSE(monitor.stalled({0.4, 0.0, 0.0}, 12.0));
  EXPECT_FALSE(monitor.stalled({0.4, 0.0, 1.0}, 25.0));
  EXPECT_TRUE(monitor.stalled({0.45, 0.0, 1.0}, 36.0));
}

TEST(Coverage, DoesNotLeakThroughAOneCellWall)
{
  Grid g{120, 120, 0.05, {0.0, 0.0}, std::vector<int8_t>(14400, 0)};
  paint(g, 60, 0, 61, 120, 100);
  paint(g, 70, 0, 71, 120, 100);
  Coverage coverage;
  coverage.observe(g, {1.0, 3.0, 0.0}, CameraModel{1.4, 4.0, 1.05});
  EXPECT_TRUE(coverage.seen(face_x(g, {3.01, 3.0})));
  EXPECT_FALSE(coverage.seen(face_x(g, {3.51, 3.0})));
}

TEST(Planner, PlansOnAWarehouseSizedMapQuickly)
{
  // 24 x 16 m at 5 cm with four racks, the size of the simulated warehouse.
  Grid g{480, 320, 0.05, {0.0, 0.0}, std::vector<int8_t>(153600, 0)};
  for (int rack = 0; rack < 4; ++rack) {
    paint(g, 140 + 60 * rack, 100, 160 + 60 * rack, 230, 100);
  }
  Planner planner;
  const auto start = std::chrono::steady_clock::now();
  EXPECT_TRUE(planner.plan(g, nullptr, {1.0, 1.0, 0.0}));
  const auto elapsed = std::chrono::steady_clock::now() - start;
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count();
  RecordProperty("plan_ms", static_cast<int>(ms));
  std::cout << "viewpoint planning took " << ms << " ms\n";
  EXPECT_LT(ms, 2000);
}
