#include <gtest/gtest.h>

#include <optional>
#include <string>

#include "rover_sensors/own_body.hpp"
#include "urdf/model.h"

namespace
{

constexpr char kRobot[] =
  R"(<robot name="r">
  <link name="base"><collision><geometry><box size="0.6 0.4 0.2"/></geometry></collision></link>
  <link name="column"><collision><origin xyz="0 0 0.1"/>
    <geometry><cylinder radius="0.05" length="0.2"/></geometry></collision></link>
  <joint name="fix" type="fixed"><parent link="base"/><child link="column"/>
    <origin xyz="0.2 0 0.1"/></joint>
  <link name="arm"/>
  <joint name="turn" type="revolute"><parent link="column"/><child link="arm"/>
    <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
  <link name="hand"><collision><geometry><box size="0.1 0.1 0.1"/></geometry></collision></link>
  <joint name="hold" type="fixed"><parent link="arm"/><child link="hand"/>
    <origin xyz="0 0 0.5"/></joint>
  <link name="wheel"><collision><geometry><sphere radius="0.1"/></geometry></collision></link>
  <joint name="roll" type="continuous"><parent link="base"/><child link="wheel"/></joint>
</robot>)";

/// The arm 0.4 m above the base's middle, stretched along x; the sensor is the base.
std::optional<tf2::Transform> where(const std::string & link)
{
  if (link == "base") {return tf2::Transform::getIdentity();}
  if (link != "arm") {return std::nullopt;}
  tf2::Quaternion turn;
  turn.setRPY(0, 1.5707963, 0);
  return tf2::Transform(turn, {0.2, 0, 0.4});
}

TEST(OwnBody, KnowsWhatMovesWhat)
{
  urdf::Model model;
  ASSERT_TRUE(model.initString(kRobot));
  const auto all = rover_sensors::solids(model, "base", 0.0, false);
  ASSERT_EQ(all.size(), 3u);  // without the wheel
  const auto moving = rover_sensors::solids(model, "base", 0.0, true);
  ASSERT_EQ(moving.size(), 1u);
  EXPECT_EQ(moving[0].carrier, "arm");
}

TEST(OwnBody, HoldsItsOwnPointsAndNoOthers)
{
  urdf::Model model;
  ASSERT_TRUE(model.initString(kRobot));
  rover_sensors::OwnBody body;
  ASSERT_TRUE(body.place(rover_sensors::solids(model, "base", 0.02, false), where));
  EXPECT_TRUE(body.holds(0.29F, 0.19F, 0.1F));    // the chassis
  EXPECT_TRUE(body.holds(0.31F, 0.0F, 0.0F));     // its padding
  EXPECT_FALSE(body.holds(0.33F, 0.0F, 0.0F));
  EXPECT_TRUE(body.holds(0.24F, 0.0F, 0.25F));    // the column
  EXPECT_FALSE(body.holds(0.26F, 0.05F, 0.25F));  // beside its round side
  EXPECT_TRUE(body.holds(0.7F, 0.0F, 0.4F));      // the hand, where the arm carried it
  EXPECT_FALSE(body.holds(0.2F, 0.0F, 0.9F));     // where it was not
}

TEST(OwnBody, SaysWhenAPlaceIsUnknown)
{
  urdf::Model model;
  ASSERT_TRUE(model.initString(kRobot));
  rover_sensors::OwnBody body;
  EXPECT_FALSE(
    body.place(
      rover_sensors::solids(model, "base", 0.0, false),
      [](const std::string &) {return std::nullopt;}));
}

}  // namespace
