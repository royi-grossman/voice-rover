// A square field of four suction cups: whether they seal on a face, and what they can hold.
// Nothing about Gazebo or ROS here. Lengths in m, forces in N, vacuum in Pa below the air around.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace rover_suction
{

struct Vec
{
  double x{0}, y{0}, z{0};
};

struct Cups
{
  double lip_diameter{0.030};     // outer edge of the lip: all of it has to lie on the box
  double inner_diameter{0.026};   // what the vacuum acts on
  double spacing{0.036};          // between the middles of neighbours
  double friction{0.5};           // rubber on cardboard
  double flex{0.002};             // how far a lip bends towards a face that is not quite there
  double tilt{0.10};              // rad between cup and face that a lip evens out

  std::array<std::array<double, 2>, 4> middles() const
  {
    const double a = spacing / 2;
    return {{{a, a}, {a, -a}, {-a, a}, {-a, -a}}};
  }

  // What one cup pulls at a vacuum.
  double pull(double vacuum) const
  {
    return vacuum * std::numbers::pi * inner_diameter * inner_diameter / 4;
  }
};

// Where the face of a box is, seen from the cups: `normal` out of the box, `middle` on the face, both
// in the frame of the lips (z out of the hand). `u`, `v`: directions of its edges, with half lengths.
struct Face
{
  Vec middle, normal, u, v;
  double half_u{0}, half_v{0};
};

inline double dot(const Vec & a, const Vec & b) {return a.x * b.x + a.y * b.y + a.z * b.z;}

// Every lip lies on the face completely and near enough. One that sucks air empties all of them.
inline bool seals(const Cups & cups, const Face & face)
{
  if (-face.normal.z < std::cos(cups.tilt)) {
    return false;
  }
  const double lip = cups.lip_diameter / 2;
  for (const auto & [x, y] : cups.middles()) {
    const Vec from{x - face.middle.x, y - face.middle.y, -face.middle.z};
    // Along the axis of the cup down to the face; negative when the lip is pressed into it.
    const double gap = dot(from, face.normal) / -face.normal.z;
    const Vec on{from.x, from.y, from.z + gap};
    if (std::abs(gap) > cups.flex + lip * std::tan(cups.tilt) ||
      std::abs(dot(on, face.u)) + lip > face.half_u ||
      std::abs(dot(on, face.v)) + lip > face.half_v)
    {
      return false;
    }
  }
  return true;
}

// Whether the cups keep a box on which `force` and `moment` pull at the middle of the lips, in their
// frame. The pull is shared between the cups as between four springs, so an edge peels off first.
// While the box is pressed against them no lip peels, wherever it is pressed. Friction does the rest.
inline bool holds(const Cups & cups, double vacuum, const Vec & force, const Vec & moment)
{
  const double most = cups.pull(vacuum), a = cups.spacing / 2;
  double pressed = 0;
  for (const auto & [x, y] : cups.middles()) {
    // Moments about x and y of forces along z: Mx = sum(y F), My = -sum(x F).
    const double load = force.z / 4 + (moment.x * y - moment.y * x) / (4 * a * a);
    if (force.z > 0 && load > most) {
      return false;
    }
    pressed += most - load;
  }
  // Sliding and twisting together, the cups at their distance from the middle.
  const double sideways = std::hypot(force.x, force.y) + std::abs(moment.z) / (a * std::sqrt(2.0));
  return sideways <= cups.friction * pressed;
}

}  // namespace rover_suction
