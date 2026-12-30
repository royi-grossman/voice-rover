// Whether somebody stands on the robot's goal, told by their legs in the lidar scan, and how far the
// robot has to step back for them.
#pragma once

#include <algorithm>
#include <cmath>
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
/// a pile, a table and a post are none. Boxes that lie on the floor are below the lidars.
[[nodiscard]] inline std::vector<Point> people_in(const std::vector<std::vector<Point>> & things)
{
  constexpr double NEAREST = 0.15, FARTHEST = 0.35;  // m; the simulated people's are 0.17 to 0.24
  std::vector<Point> people;
  for (auto a = things.begin(); a != things.end(); ++a) {
    for (auto b = a + 1; b != things.end(); ++b) {
      const Point left = middle(*a), right = middle(*b);
      const double apart = distance(left, right);
      if (apart >= NEAREST && apart <= FARTHEST) {
        people.push_back({(left.x + right.x) / 2, (left.y + right.y) / 2});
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

  /// `things` as narrow as a leg at the time `now`, in the frame of the goal.
  void see(
    const std::vector<std::vector<Point>> & things, const Point & goal, double radius, double now)
  {
    if (!goal_ || distance(*goal_, goal) > 0.1) {at_.reset();}
    goal_ = goal;
    if (!there(now)) {at_.reset();}
    const auto people = people_in(things);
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

}  // namespace rover_navigation
