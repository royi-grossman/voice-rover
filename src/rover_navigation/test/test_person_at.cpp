#include <gtest/gtest.h>

#include "rover_navigation/person_at.hpp"

using rover_interfaces::msg::Person;
using rover_interfaces::msg::PersonArray;
using rover_navigation::person_at;

static PersonArray somebody(double x, double y, float unseen = 0.0F)
{
  Person person;
  person.pose.pose.position.x = x;
  person.pose.pose.position.y = y;
  person.unseen = unseen;
  PersonArray people;
  people.people.push_back(person);
  return people;
}

TEST(PersonAt, SomebodyOnTheGoalCounts)
{
  EXPECT_TRUE(person_at(somebody(-4.93, 5.6), -5.0, 5.6, 0.8, 2.0));
}

TEST(PersonAt, SomebodyFartherAwayDoesNot)
{
  EXPECT_FALSE(person_at(somebody(-4.0, 5.6), -5.0, 5.6, 0.8, 2.0));
  EXPECT_FALSE(person_at(PersonArray(), -5.0, 5.6, 0.8, 2.0));
}

TEST(PersonAt, WhoWasNotSeenForLongMayHaveLeft)
{
  EXPECT_TRUE(person_at(somebody(-5.0, 5.6, 1.0F), -5.0, 5.6, 0.8, 2.0));
  EXPECT_FALSE(person_at(somebody(-5.0, 5.6, 3.0F), -5.0, 5.6, 0.8, 2.0));
}
