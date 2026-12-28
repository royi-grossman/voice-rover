// The robot's own shape, from the collision shapes of its URDF. ROS-free apart from tf2's types.
#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "tf2/LinearMath/Transform.h"
#include "urdf_model/model.h"

namespace rover_sensors
{

/// A box, or a cylinder along z, both around their centre. A ball counts as a box.
struct Solid
{
  std::string carrier;  ///< The link that moves it: the next one above it on a joint that moves.
  tf2::Transform pose;  ///< In that link.
  double x{0.0};        ///< Half sizes, or the radius ...
  double y{0.0};
  double z{0.0};        ///< ... and half the length.
  bool round{false};

  [[nodiscard]] double reach() const {return round ? std::hypot(x, z) : std::hypot(x, y, z);}
};

[[nodiscard]] inline tf2::Transform to_tf(const urdf::Pose & pose)
{
  const auto & p = pose.position;
  const auto & r = pose.rotation;
  return tf2::Transform({r.x, r.y, r.z, r.w}, {p.x, p.y, p.z});
}

/// The collision shapes of all links, `padding` metres thicker on every side, without the wheels.
/// `moving_only` leaves out what is fixed to `root`.
[[nodiscard]] inline std::vector<Solid> solids(
  const urdf::ModelInterface & model, const std::string & root, double padding, bool moving_only)
{
  std::vector<Solid> result;
  const std::function<void(const urdf::Link &, const std::string &, const tf2::Transform &)> visit =
    [&](const urdf::Link & link, const std::string & carrier, const tf2::Transform & pose) {
      for (const auto & collision : link.collision_array) {
        if (!collision->geometry || (moving_only && carrier == root)) {continue;}
        Solid s{carrier, pose * to_tf(collision->origin)};
        switch (collision->geometry->type) {
          case urdf::Geometry::BOX: {
              const auto & box = static_cast<const urdf::Box &>(*collision->geometry).dim;
              s.x = box.x / 2, s.y = box.y / 2, s.z = box.z / 2;
              break;
            }
          case urdf::Geometry::CYLINDER: {
              const auto & tube = static_cast<const urdf::Cylinder &>(*collision->geometry);
              s.x = s.y = tube.radius, s.z = tube.length / 2, s.round = true;
              break;
            }
          case urdf::Geometry::SPHERE:
            s.x = s.y = s.z = static_cast<const urdf::Sphere &>(*collision->geometry).radius;
            break;
          default:
            continue;
        }
        s.x += padding, s.y += padding, s.z += padding;
        result.push_back(s);
      }
      for (const auto & joint : link.child_joints) {
        const auto child = model.getLink(joint->child_link_name);
        if (!child || joint->type == urdf::Joint::CONTINUOUS) {continue;}
        if (joint->type == urdf::Joint::FIXED) {
          visit(*child, carrier, pose * to_tf(joint->parent_to_joint_origin_transform));
        } else {
          visit(*child, child->name, tf2::Transform::getIdentity());
        }
      }
    };
  if (const auto link = model.getLink(root)) {
    visit(*link, root, tf2::Transform::getIdentity());
  }
  return result;
}

/// The solids at one moment, seen from a sensor.
class OwnBody
{
public:
  /// `sensor_from_carrier` gives the pose of a link in the sensor's frame, nothing if unknown.
  /// False if one is unknown.
  bool place(
    const std::vector<Solid> & solids,
    const std::function<std::optional<tf2::Transform>(const std::string &)> & sensor_from_carrier)
  {
    placed_.clear();
    std::string carrier;
    std::optional<tf2::Transform> pose;
    for (const Solid & solid : solids) {
      if (!pose || solid.carrier != carrier) {
        carrier = solid.carrier;
        pose = sensor_from_carrier(carrier);
        if (!pose) {return false;}
      }
      const tf2::Transform at = *pose * solid.pose;
      const tf2::Transform inverse = at.inverse();
      Placed p;
      for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
          p.turn[row][column] = static_cast<float>(inverse.getBasis()[row][column]);
        }
        p.shift[row] = static_cast<float>(inverse.getOrigin()[row]);
        p.centre[row] = static_cast<float>(at.getOrigin()[row]);
      }
      p.reach2 = static_cast<float>(solid.reach() * solid.reach());
      p.x = static_cast<float>(solid.x), p.y = static_cast<float>(solid.y);
      p.z = static_cast<float>(solid.z), p.round = solid.round;
      placed_.push_back(p);
    }
    return true;
  }

  [[nodiscard]] bool holds(float x, float y, float z) const
  {
    for (const Placed & p : placed_) {
      const float dx = x - p.centre[0], dy = y - p.centre[1], dz = z - p.centre[2];
      if (dx * dx + dy * dy + dz * dz > p.reach2) {continue;}
      const auto along = [&](int row) {
          return p.turn[row][0] * x + p.turn[row][1] * y + p.turn[row][2] * z + p.shift[row];
        };
      const float a = along(0), b = along(1), c = along(2);
      if (std::abs(c) > p.z) {continue;}
      if (p.round ? a * a + b * b <= p.x * p.x : std::abs(a) <= p.x && std::abs(b) <= p.y) {
        return true;
      }
    }
    return false;
  }

private:
  struct Placed
  {
    float turn[3][3];
    float shift[3];
    float centre[3];
    float reach2;
    float x, y, z;
    bool round;
  };
  std::vector<Placed> placed_;
};

}  // namespace rover_sensors
