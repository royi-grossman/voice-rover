#include <gtest/gtest.h>

#include <chrono>
#include <iostream>
#include <string>
#include <vector>

#include "rover_explore/planner.hpp"

using rover_explore::CameraModel;
using rover_explore::Coverage;
using rover_explore::Goal;
using rover_explore::Grid;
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
TEST(Planner, InspectionReadsABladeSignThatIsMissingFromTheMap)
{
  Grid g = room(80, 80);
  paint(g, 79, 0, 80, 80, 100);  // the wall it hangs on
  PlannerParams params;
  params.camera = CameraModel{1.4, 3.0, 1.0, 0.55};
  Planner planner(params);
  const Point blade{7.7, 4.05};  // faces look along -y and +y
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
TEST(Planner, GoesToLookAtBothSidesOfAProtrudingSign)
{
  Grid g = room(80, 80);
  paint(g, 79, 0, 80, 80, 100);  // wall on the right
  paint(g, 75, 40, 79, 41, 100);  // blade sticking out of it
  const CameraModel model{1.4, 3.0, 1.0};
  PlannerParams params;
  params.camera = model;
  Planner planner(params);
  const Face below{g.centre(g.cell({7.65, 4.05})), Cell{0, -1}};
  const Face above{g.centre(g.cell({7.65, 4.05})), Cell{0, 1}};
  Pose2 robot{5.5, 4.05, 0.0};  // square in front of the wall, edge-on to the sign
  planner.observe(g, robot);
  EXPECT_FALSE(planner.coverage().seen(below));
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
