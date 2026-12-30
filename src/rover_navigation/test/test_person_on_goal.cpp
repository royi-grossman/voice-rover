#include <gtest/gtest.h>

#include <vector>

#include "rover_navigation/person_on_goal.hpp"

using rover_navigation::PersonOnGoal;
using rover_navigation::Point;
using rover_navigation::people_in;
using rover_navigation::step_from;

namespace
{

using Things = std::vector<std::vector<Point>>;

std::vector<Point> thing(double x, double y) {return {{x, y - 0.05}, {x, y}, {x, y + 0.05}};}

Things legs(double x, double y) {return {thing(x, y - 0.1), thing(x, y + 0.1)};}

const Point kGoal{5.0, 5.0};
constexpr double kRadius = 0.65;

double plenty(double) {return 3.0;}

}  // namespace

TEST(PeopleIn, TwoLegsArePersonAndOneThingIsNot)
{
  const auto people = people_in(legs(2.0, 1.0));
  ASSERT_EQ(people.size(), 1U);
  EXPECT_NEAR(people[0].x, 2.0, 1e-9);
  EXPECT_NEAR(people[0].y, 1.0, 1e-9);
  EXPECT_TRUE(people_in({thing(2.0, 1.0)}).empty());  // a post, or a box that stands alone
  EXPECT_TRUE(people_in({thing(2.0, 1.0), thing(2.0, 1.6)}).empty());  // two of them
  EXPECT_TRUE(people_in({}).empty());
}

TEST(OnGoal, SomebodyIsThereWhileOneLegHidesTheOther)
{
  PersonOnGoal person;
  EXPECT_FALSE(person.there(0.0));
  person.see({thing(5.0, 5.0)}, kGoal, kRadius, 0.0);
  EXPECT_FALSE(person.there(0.0));  // only one narrow thing: not told from a post
  person.see(legs(5.2, 5.0), kGoal, kRadius, 0.1);
  EXPECT_TRUE(person.there(0.1));
  for (double t = 0.2; t < 8.0; t += 0.1) {
    person.see({thing(5.2, 4.9)}, kGoal, kRadius, t);
  }
  EXPECT_TRUE(person.there(8.0));
  person.see({}, kGoal, kRadius, 8.5);
  EXPECT_TRUE(person.there(8.5));
  person.see({}, kGoal, kRadius, 9.5);
  EXPECT_FALSE(person.there(9.5));
}

TEST(OnGoal, HasLeftAsSoonAsBothLegsAreSeenFarEnoughAway)
{
  PersonOnGoal person;
  person.see(legs(5.6, 5.0), kGoal, kRadius, 0.0);
  EXPECT_TRUE(person.there(0.0));
  person.see(legs(5.7, 5.0), kGoal, kRadius, 0.1);  // not back and forth at the edge
  EXPECT_TRUE(person.there(0.1));
  person.see(legs(5.8, 5.0), kGoal, kRadius, 0.2);
  EXPECT_FALSE(person.there(0.2));
  person.see(legs(5.7, 5.0), kGoal, kRadius, 0.3);
  EXPECT_FALSE(person.there(0.3));
}

TEST(OnGoal, AnotherGoalIsAnotherQuestion)
{
  PersonOnGoal person;
  person.see(legs(5.0, 5.0), kGoal, kRadius, 0.0);
  person.see(legs(5.0, 5.0), {8.0, 5.0}, kRadius, 0.1);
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
