#include <gtest/gtest.h>

#include "rover_suction/cups.hpp"

using rover_suction::Cups;
using rover_suction::Face;
using rover_suction::Vec;
using rover_suction::holds;
using rover_suction::seals;

namespace
{
constexpr double CARDBOARD = 40e3;  // Pa
constexpr double G = 9.81;

Face lid(double x = 0, double y = 0, double gap = 0, double size = 0.09, double yaw = 0)
{
  Face face;
  face.middle = {x, y, gap};
  face.normal = {0, 0, -1};
  face.u = {std::cos(yaw), std::sin(yaw), 0};
  face.v = {-std::sin(yaw), std::cos(yaw), 0};
  face.half_u = face.half_v = size / 2;
  return face;
}

Vec hanging(double mass, double pulled = 1.0) {return {0, 0, mass * G * pulled};}
}  // namespace

TEST(Cups, SealOnlyWhereEveryLipLiesOnTheFace)
{
  const Cups cups;
  EXPECT_TRUE(seals(cups, lid()));
  EXPECT_TRUE(seals(cups, lid(0.011, -0.011)));
  EXPECT_FALSE(seals(cups, lid(0.013)));  // a lip hangs over the edge
  EXPECT_FALSE(seals(cups, lid(0, 0, 0, 0.06)));
  EXPECT_TRUE(seals(cups, lid(0, 0, 0, 0.09, 0.2)));
}

TEST(Cups, DoNotSealAtADistance)
{
  EXPECT_TRUE(seals(Cups{}, lid(0, 0, 0.002)));
  EXPECT_FALSE(seals(Cups{}, lid(0, 0, 0.006)));
  EXPECT_FALSE(seals(Cups{}, lid(0, 0, -0.006)));
}

TEST(Cups, DoNotSealOnAFaceThatIsTilted)
{
  for (const auto & [angle, expected] : {std::pair{0.05, true}, {0.2, false}}) {
    Face face = lid();
    face.normal = {std::sin(angle), 0, -std::cos(angle)};
    face.u = {std::cos(angle), 0, std::sin(angle)};
    EXPECT_EQ(seals(Cups{}, face), expected) << angle;
  }
  Face from_below = lid();
  from_below.normal = {0, 0, 1};
  EXPECT_FALSE(seals(Cups{}, from_below));
}

TEST(Cups, HoldWhatTheVacuumCarries)
{
  const Cups cups;
  EXPECT_NEAR(4 * cups.pull(CARDBOARD), 85, 1);
  EXPECT_TRUE(holds(cups, CARDBOARD, hanging(3), {}));
  EXPECT_TRUE(holds(cups, CARDBOARD, hanging(8), {}));
  EXPECT_FALSE(holds(cups, CARDBOARD, hanging(9), {}));
  EXPECT_FALSE(holds(cups, CARDBOARD / 10, hanging(1), {}));
}

TEST(Cups, PeelOffWhenABoxIsHeldFarFromItsMiddle)
{
  const auto held = [](double mass, double aside) {
      return holds(Cups{}, CARDBOARD, hanging(mass), {0, -mass * G * aside, 0});
    };
  EXPECT_TRUE(held(1.0, 0.10));
  EXPECT_FALSE(held(2.0, 0.10));
  EXPECT_TRUE(held(2.0, 0.0));
}

TEST(Cups, SlideWhenPulledSideways)
{
  EXPECT_TRUE(holds(Cups{}, CARDBOARD, {20, 0, 20}, {}));
  EXPECT_FALSE(holds(Cups{}, CARDBOARD, {40, 0, 20}, {}));
  EXPECT_FALSE(holds(Cups{}, CARDBOARD, {0, 0, 20}, {0, 0, 1.0}));
}

TEST(Cups, ABoxPressedAgainstThemStays)
{
  EXPECT_TRUE(holds(Cups{}, CARDBOARD, {0, 0, -200}, {}));
  EXPECT_TRUE(holds(Cups{}, CARDBOARD, {0, 0, -200}, {5, 5, 0}));  // on one corner
}
