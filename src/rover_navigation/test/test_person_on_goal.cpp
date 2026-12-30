#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <vector>

#include "recorded_scans.hpp"
#include "rover_navigation/person_on_goal.hpp"

using rover_navigation::PersonOnGoal;
using rover_navigation::Point;
using rover_navigation::distance;
using rover_navigation::people_in;
using rover_navigation::place_aside;
using rover_navigation::step_from;

namespace
{

using Things = std::vector<std::vector<Point>>;

std::vector<Point> thing(double x, double y) {return {{x, y - 0.05}, {x, y}, {x, y + 0.05}};}

Things legs(double x, double y) {return {thing(x, y - 0.1), thing(x, y + 0.1)};}

std::vector<Point> all(const Things & things)
{
  std::vector<Point> points;
  for (const auto & one : things) {
    points.insert(points.end(), one.begin(), one.end());
  }
  return points;
}

/// The robot sees these things and nothing else.
void see(PersonOnGoal & person, const Things & things, const Point & goal, double now)
{
  person.see(things, all(things), goal, 0.65, now);
}

/// How many pairs of legs the robot would see in a recorded scan, with and without what is beside them.
std::array<std::size_t, 2> people(const recorded::Piece & piece)
{
  const auto rays = static_cast<std::size_t>(std::lround(2 * M_PI / piece.step));
  std::vector<float> ranges(rays, INFINITY);
  std::vector<Point> readings;
  for (std::size_t i = 0; i < piece.ranges.size(); ++i) {
    if (piece.ranges[i] == 0) {continue;}
    ranges[i] = static_cast<float>(piece.ranges[i]) / 1000.0F;
    const double angle = piece.first + static_cast<double>(i) * piece.step;
    readings.push_back({ranges[i] * std::cos(angle), ranges[i] * std::sin(angle)});
  }
  const auto things = rover_navigation::narrow_things(
    ranges, piece.first, piece.step, 0.05, {}, 0.25);
  return {people_in(things, readings).size(), people_in(things, {}).size()};
}

/// A wall of readings between two points.
std::vector<Point> wall(const Point & a, const Point & b)
{
  std::vector<Point> points;
  for (int i = 0; i <= 100; ++i) {
    points.push_back({a.x + (b.x - a.x) * i / 100, a.y + (b.y - a.y) * i / 100});
  }
  return points;
}

const Point kGoal{5.0, 5.0};

double plenty(double) {return 3.0;}

}  // namespace

TEST(PeopleIn, TwoLegsArePersonAndOneThingIsNot)
{
  const auto alone = [](const Things & things) {return people_in(things, all(things));};
  const auto people = alone(legs(2.0, 1.0));
  ASSERT_EQ(people.size(), 1U);
  EXPECT_NEAR(people[0].x, 2.0, 1e-9);
  EXPECT_NEAR(people[0].y, 1.0, 1e-9);
  EXPECT_TRUE(alone({thing(2.0, 1.0)}).empty());  // a post, or a box that stands alone
  EXPECT_TRUE(alone({thing(2.0, 1.0), thing(2.0, 1.6)}).empty());  // two of them
  EXPECT_TRUE(alone({}).empty());
}

TEST(PeopleIn, BoxesOfAPileAreNobody)
{
  for (const auto * pile : {&recorded::kPileGap, &recorded::kPileCorner, &recorded::kNarrowPile}) {
    EXPECT_EQ(people(*pile)[0], 0U);
  }
  EXPECT_GE(people(recorded::kPileGap)[1], 1U) << "they would be without what is beside them";
}

TEST(PeopleIn, RecordedPeopleAreSeen)
{
  EXPECT_EQ(people(recorded::kPerson)[0], 1U);
  EXPECT_EQ(people(recorded::kPersonOnGoal)[0], 1U);
}

TEST(OnGoal, SomebodyIsThereWhileOneLegHidesTheOther)
{
  PersonOnGoal person;
  EXPECT_FALSE(person.there(0.0));
  see(person, {thing(5.0, 5.0)}, kGoal, 0.0);
  EXPECT_FALSE(person.there(0.0));  // only one narrow thing: not told from a post
  see(person, legs(5.2, 5.0), kGoal, 0.1);
  EXPECT_TRUE(person.there(0.1));
  for (double t = 0.2; t < 8.0; t += 0.1) {
    see(person, {thing(5.2, 4.9)}, kGoal, t);
  }
  EXPECT_TRUE(person.there(8.0));
  see(person, {}, kGoal, 8.5);
  EXPECT_TRUE(person.there(8.5));
  see(person, {}, kGoal, 9.5);
  EXPECT_FALSE(person.there(9.5));
}

TEST(OnGoal, HasLeftAsSoonAsBothLegsAreSeenFarEnoughAway)
{
  PersonOnGoal person;
  see(person, legs(5.6, 5.0), kGoal, 0.0);
  EXPECT_TRUE(person.there(0.0));
  see(person, legs(5.7, 5.0), kGoal, 0.1);  // not back and forth at the edge
  EXPECT_TRUE(person.there(0.1));
  see(person, legs(5.8, 5.0), kGoal, 0.2);
  EXPECT_FALSE(person.there(0.2));
  see(person, legs(5.7, 5.0), kGoal, 0.3);
  EXPECT_FALSE(person.there(0.3));
}

TEST(OnGoal, AnotherGoalIsAnotherQuestion)
{
  PersonOnGoal person;
  see(person, legs(5.0, 5.0), kGoal, 0.0);
  see(person, legs(5.0, 5.0), {8.0, 5.0}, 0.1);
  EXPECT_FALSE(person.there(0.1));
}

TEST(StepFrom, GoesStraightAwayFromThePersonUntilTheyHaveRoom)
{
  EXPECT_NEAR(step_from({0.7, 0.1}, {0.65, 0.0}, 1.8, 0.35, plenty), -1.15, 1e-6);
  EXPECT_NEAR(step_from({-0.7, 0.1}, {-0.65, 0.0}, 1.8, 0.35, plenty), 1.15, 1e-6);
  EXPECT_EQ(step_from({1.9, 0.0}, {1.85, 0.0}, 1.8, 0.35, plenty), 0.0);
  EXPECT_EQ(step_from({1.8, 0.0}, {1.75, 0.0}, 1.8, 0.35, plenty), 0.0);  // not worth it
}

TEST(StepFrom, StopsBeforeAWallButLeavesWhatIsNearAlready)
{
  const auto wall = [](double ahead) {return 0.8 + ahead;};  // 0.8 m behind the robot
  EXPECT_NEAR(step_from({0.7, 0.0}, {0.65, 0.0}, 1.8, 0.35, wall), -0.45, 1e-6);
  const auto person = [](double ahead) {return 0.2 - ahead;};  // whom it steps away from
  EXPECT_NEAR(step_from({0.6, 0.0}, {0.65, 0.0}, 1.8, 0.35, person), -1.15, 1e-6);
  const auto between = [](double ahead) {return 0.2 + ahead;};  // near on the other side as well
  EXPECT_EQ(step_from({0.6, 0.0}, {0.65, 0.0}, 1.8, 0.35, between), 0.0);
}

TEST(PlaceAside, LeavesTheCornerBetweenThePersonAndTheForklift)
{
  // As in the aisle, the robot faces the forklift with the person at its back.
  const Point person{-0.72, 0.51};
  auto readings = wall({0.7, 1.0}, {0.7, -0.8});
  readings.push_back(person);
  const auto place = place_aside(person, readings);
  ASSERT_TRUE(place);
  EXPECT_GE(distance(*place, person), 1.4);
  for (const auto & p : readings) {
    EXPECT_GE(distance(p, *place), 0.5);
    for (int i = 0; i <= 10; ++i) {
      const Point on_the_way{place->x * i / 10, place->y * i / 10};
      EXPECT_GE(distance(p, on_the_way), 0.42);
      EXPECT_GE(distance(person, on_the_way), 0.8);
    }
  }
}

TEST(PlaceAside, StaysWhereNothingIsFreeOrSomebodyIsTooNearToTurn)
{
  const Point person{-1.0, 0.0};
  auto cell = wall({0.6, 0.6}, {0.6, -0.6});
  for (const auto & side : {wall({-1.2, 0.6}, {0.6, 0.6}), wall({-1.2, -0.6}, {0.6, -0.6})}) {
    cell.insert(cell.end(), side.begin(), side.end());
  }
  cell.push_back(person);
  EXPECT_FALSE(place_aside(person, cell));
  EXPECT_TRUE(place_aside(person, {person}));
  EXPECT_FALSE(place_aside({-0.7, 0.0}, {{-0.7, 0.0}}));
}
