// Whether somebody stands on the robot's goal, told by their legs in the lidar scan, and how far the
// robot has to step back for them.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "rover_navigation/turning_room.hpp"

namespace rover_navigation
{

inline double distance(const Point & a, const Point & b) {return std::hypot(a.x - b.x, a.y - b.y);}

inline Point middle(const std::vector<Point> & thing)
{
  Point sum;
  for (const auto & p : thing) {
    sum.x += p.x;
    sum.y += p.y;
  }
  const auto n = static_cast<double>(thing.size());
  return {sum.x / n, sum.y / n};
}

/// Where people stand: in the middle between two narrow things as far apart as two legs. A box alone,
/// a pile, a table and a post are none. Two boxes of an upper layer with a gap between them look like
/// legs too, but a pile goes on beside them: on the recorded scans at most 0.50 m from their middle,
/// while next to nothing was within 1 m of real legs. `readings` is the whole scan in the same frame.
[[nodiscard]] inline std::vector<Point> people_in(
  const std::vector<std::vector<Point>> & things, const std::vector<Point> & readings)
{
  constexpr double NEAREST = 0.15, FARTHEST = 0.35;  // m; the simulated people's are 0.17 to 0.24
  constexpr double ALONE = 0.6;  // m
  constexpr double SAME = 0.03;  // m from a leg, a reading at its edge is still the leg
  const auto part_of = [](const Point & p, const std::vector<Point> & thing) {
      return std::any_of(
        thing.begin(), thing.end(), [&](const Point & q) {return distance(p, q) < SAME;});
    };
  std::vector<Point> people;
  for (auto a = things.begin(); a != things.end(); ++a) {
    for (auto b = a + 1; b != things.end(); ++b) {
      const Point left = middle(*a), right = middle(*b);
      const double apart = distance(left, right);
      if (apart < NEAREST || apart > FARTHEST) {continue;}
      const Point person{(left.x + right.x) / 2, (left.y + right.y) / 2};
      if (std::none_of(
          readings.begin(), readings.end(), [&](const Point & p) {
            return distance(p, person) < ALONE && !part_of(p, *a) && !part_of(p, *b);
          }))
      {
        people.push_back(person);
      }
    }
  }
  return people;
}

/// Remembers from scan to scan whether somebody stands on the goal. From the side one leg hides the
/// other, in one scan out of five and for up to 7 s. So whoever was seen with both stays there while
/// one is seen, and `FORGET` seconds longer.
class PersonOnGoal
{
public:
  static constexpr double FORGET = 1.0;  // s
  static constexpr double SPARE = 0.1;  // m that somebody has to be farther away to have left

  /// `things` as narrow as a leg and all `readings` at the time `now`, in the frame of the goal.
  void see(
    const std::vector<std::vector<Point>> & things, const std::vector<Point> & readings,
    const Point & goal, double radius, double now)
  {
    if (!goal_ || distance(*goal_, goal) > 0.1) {at_.reset();}
    goal_ = goal;
    if (!there(now)) {at_.reset();}
    const auto people = people_in(things, readings);
    const double reach = at_ ? radius + SPARE : radius;
    const auto nearest = std::min_element(
      people.begin(), people.end(), [&](const Point & a, const Point & b) {
        return distance(a, goal) < distance(b, goal);
      });
    if (nearest != people.end() && distance(*nearest, goal) <= reach) {
      at_ = *nearest;
      seen_ = now;
    } else if (at_) {
      const auto close = [&](const Point & p, double within) {return distance(p, *at_) <= within;};
      if (std::any_of(people.begin(), people.end(), [&](auto & p) {return close(p, 0.5);})) {
        at_.reset();  // seen with both legs, and no longer on the goal
      } else if (std::any_of(
          things.begin(), things.end(), [&](const auto & thing) {
            const Point leg = middle(thing);
            return close(leg, 0.3) && distance(leg, goal) <= reach;
          }))
      {
        seen_ = now;
      }
    }
  }

  [[nodiscard]] bool there(double now) const {return at_ && now - seen_ <= FORGET;}

  /// Where, if somebody is there.
  [[nodiscard]] const std::optional<Point> & at() const {return at_;}

private:
  std::optional<Point> goal_, at_;
  double seen_{0.0};
};

/// How far the robot has to drive straight on, or back if negative, until it is `hold` from the goal:
/// always to the side away from the person, without turning. `goal` and `person` are in the robot's
/// frame. `room_at(ahead)` is the room round the robot after driving that far. It ends earlier rather
/// than coming closer than `enough` to anything. Steps of less than 0.1 m are not worth it.
template<typename RoomAt>
[[nodiscard]] double step_from(
  const Point & person, const Point & goal, double hold, double enough, RoomAt room_at)
{
  constexpr double STEP = 0.05, MOST = 1.5;  // m
  const double side = person.x > 0.0 ? -1.0 : 1.0;
  const double least = std::min(enough, room_at(0.0));
  double far = 0.0;
  while (far < MOST && std::hypot(goal.x - side * far, goal.y) < hold &&
    room_at(side * (far + STEP)) >= least)
  {
    far += STEP;
  }
  return far < 0.1 ? 0.0 : side * far;
}

/// A place where the robot is out of the way of somebody, if it has to turn and drive there because
/// there is no room for a step: in a straight line, never nearer to them than now or than `PASS`, and
/// the one that takes the least driving and turning. All in the robot's frame, `readings` is the scan.
/// Nothing if there is no such place, or if the robot stands too near to them to turn.
[[nodiscard]] inline std::optional<Point> place_aside(
  const Point & person, const std::vector<Point> & readings)
{
  constexpr double OFF = 1.4;  // m from them: they walk on up to 0.9 m from the robot
  constexpr double PASS = 0.8;  // m from their middle to the robot's: 0.3 m between them in a turn
  constexpr double ROOM = 0.5, WAY = 0.42;  // m round the robot's middle, there and on the way
  constexpr double FARTHEST = 2.5, STEP = 0.1;  // m
  constexpr int DIRECTIONS = 36;
  constexpr double TURN = 0.3;  // m of driving that a radian is worth
  const Point here;
  const double now = distance(here, person);
  if (now < PASS - 0.05) {return std::nullopt;}
  const auto room = [&](const Point & at) {
      double nearest = std::numeric_limits<double>::infinity();
      for (const auto & p : readings) {
        nearest = std::min(nearest, distance(p, at));
      }
      return nearest;
    };
  const double way = std::min(WAY, room(here));
  std::optional<Point> best;
  double least = std::numeric_limits<double>::infinity();
  for (int i = 0; i < DIRECTIONS; ++i) {
    const double angle = std::remainder(2.0 * M_PI * i / DIRECTIONS, 2.0 * M_PI);
    for (double far = STEP; far <= FARTHEST; far += STEP) {
      const Point at{far * std::cos(angle), far * std::sin(angle)};
      const double around = room(at), apart = distance(at, person);
      if (around < way || apart < std::min(now, PASS)) {break;}
      if (around < ROOM || apart < OFF) {continue;}
      const double cost = far + TURN * std::abs(angle);
      if (cost < least) {
        least = cost;
        best = at;
      }
      break;
    }
  }
  return best;
}

}  // namespace rover_navigation
