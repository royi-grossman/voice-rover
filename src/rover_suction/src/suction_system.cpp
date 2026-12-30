// Suction cups in Gazebo: with the valve open they hold a box they really touch, as long as the
// vacuum is stronger than what pulls at them.
//
// Physics finds the contact and carries the box: between hand and box there is a fixed joint. When
// it is made and when it breaks is decided here, from the vacuum, the geometry of the touched face
// and the forces on the box. Outside it shows nothing but a vacuum, as the sensor on a real one does.
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/float.pb.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Geometry.hh>

#include "rover_suction/cups.hpp"

namespace rover_suction
{

namespace sim = gz::sim;
using gz::math::Pose3d;
using gz::math::Vector3d;

constexpr double AIR = 0.05;        // s, in which the vacuum builds up and is let out again
constexpr double SMOOTH = 0.02;     // s over which the forces on the box are averaged
constexpr double GRIPPED = 0.5;     // share of the full vacuum at which the box counts as held
constexpr double LET_GO = 0.1;      // and at which it is let go
constexpr int REPORT_EVERY = 5;     // steps

Vec vec(const Vector3d & v) {return {v.X(), v.Y(), v.Z()};}

class Suction : public sim::System, public sim::ISystemConfigure, public sim::ISystemPreUpdate,
  public sim::ISystemPostUpdate
{
public:
  void Configure(
    const sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    sim::EntityComponentManager &, sim::EventManager &) override
  {
    model_ = sim::Model(entity);
    const auto text = [&](const char * name, const char * otherwise) {
        return sdf->Get<std::string>(name, otherwise).first;
      };
    const auto number = [&](const char * name, double otherwise) {
        return sdf->Get<double>(name, otherwise).first;
      };
    link_name_ = text("link", "suction_lips");
    full_ = number("vacuum", 40e3);
    leak_ = number("leak", 4e3);
    offset_ = Pose3d(0, 0, number("lips", 0.0), 0, 0, 0);
    cups_.lip_diameter = number("lip_diameter", cups_.lip_diameter);
    cups_.inner_diameter = number("inner_diameter", cups_.inner_diameter);
    cups_.spacing = number("spacing", cups_.spacing);
    node_.Subscribe(text("valve_topic", "/suction/valve"), &Suction::on_valve, this);
    vacuum_topic_ = node_.Advertise<gz::msgs::Float>(text("vacuum_topic", "/suction/vacuum"));
  }

  void PreUpdate(const sim::UpdateInfo & info, sim::EntityComponentManager & ecm) override
  {
    if (info.paused || !ready(ecm)) {
      return;
    }
    const double dt = std::chrono::duration<double>(info.dt).count();
    std::optional<Touched> touched;
    if (joint_ != sim::kNullEntity) {
      if (!ecm.HasEntity(box_)) {
        drop(ecm, "the box is gone");
      }
    } else if (open_) {
      touched = sealed(ecm);
    }
    const bool closed = joint_ != sim::kNullEntity || touched;
    const double towards = !open_ ? 0.0 : closed ? full_ : leak_;
    vacuum_ += (towards - vacuum_) * (1 - std::exp(-dt / AIR));

    if (touched && !touched->fixed && vacuum_ > GRIPPED * full_) {
      attach(ecm, *touched);
    } else if (joint_ != sim::kNullEntity) {
      if (vacuum_ < LET_GO * full_) {
        drop(ecm, "let go");
      } else if (!carries(ecm, dt)) {
        gzerr << "suction: " << force_ << " N and " << moment_ << " Nm are too much" << std::endl;
        drop(ecm, "torn off");
      }
    }
  }

  void PostUpdate(const sim::UpdateInfo & info, const sim::EntityComponentManager &) override
  {
    if (!info.paused && info.iterations % REPORT_EVERY == 0) {
      gz::msgs::Float msg;
      msg.set_data(static_cast<float>(vacuum_ / 1000));  // kPa
      vacuum_topic_.Publish(msg);
    }
  }

private:
  struct Touched
  {
    sim::Entity link;
    bool fixed;  // table, floor: it seals there too, but nothing is lifted
  };

  void on_valve(const gz::msgs::Boolean & msg) {open_ = msg.data();}

  bool ready(sim::EntityComponentManager & ecm)
  {
    if (lips_ != sim::kNullEntity) {
      return true;
    }
    lips_ = model_.LinkByName(ecm, link_name_);
    if (lips_ == sim::kNullEntity) {
      return false;
    }
    for (const auto & collision : sim::Link(lips_).Collisions(ecm)) {
      feel(ecm, collision);
      lip_collisions_.push_back(collision);
    }
    return true;
  }

  // From the next step on physics writes down what touches this shape.
  static void feel(sim::EntityComponentManager & ecm, sim::Entity collision)
  {
    if (!ecm.Component<sim::components::ContactSensorData>(collision)) {
      ecm.CreateComponent(collision, sim::components::ContactSensorData());
    }
  }

  std::optional<Touched> sealed(const sim::EntityComponentManager & ecm) const
  {
    for (const auto & own : lip_collisions_) {
      const auto * contacts = ecm.Component<sim::components::ContactSensorData>(own);
      if (!contacts) {
        continue;
      }
      for (const auto & contact : contacts->Data().contact()) {
        const auto first = contact.collision1().id(), second = contact.collision2().id();
        const sim::Entity other = first == own ? second : first;
        const sim::Entity link = ecm.ParentEntity(other);
        const sim::Entity model = sim::topLevelModel(other, ecm);
        const auto face = face_below(ecm, other);
        if (model != model_.Entity() && face && seals(cups_, *face)) {
          return Touched{link, sim::Model(model).Static(ecm)};
        }
      }
    }
    return std::nullopt;
  }

  // The side of a box that is turned towards the lips, in their frame. Only boxes have flat sides here.
  std::optional<Face> face_below(const sim::EntityComponentManager & ecm, sim::Entity shape) const
  {
    const auto * geometry = ecm.Component<sim::components::Geometry>(shape);
    if (!geometry || !geometry->Data().BoxShape()) {
      return std::nullopt;
    }
    const Vector3d half = geometry->Data().BoxShape()->Size() / 2;
    const Pose3d box = lips(ecm).Inverse() * sim::worldPose(shape, ecm);
    const Vector3d axes[] = {box.Rot().XAxis(), box.Rot().YAxis(), box.Rot().ZAxis()};
    int side = 0;
    for (int i = 1; i < 3; ++i) {
      side = std::abs(axes[i].Z()) > std::abs(axes[side].Z()) ? i : side;
    }
    const Vector3d normal = axes[side] * (axes[side].Z() > 0 ? -1.0 : 1.0);
    const int u = (side + 1) % 3, v = (side + 2) % 3;
    return Face{vec(box.Pos() + normal * half[side]), vec(normal), vec(axes[u]), vec(axes[v]),
      half[u], half[v]};
  }

  Pose3d lips(const sim::EntityComponentManager & ecm) const
  {
    return sim::worldPose(lips_, ecm) * offset_;
  }

  void attach(sim::EntityComponentManager & ecm, const Touched & touched)
  {
    box_ = touched.link;
    sim::Link(box_).EnableVelocityChecks(ecm);
    for (const auto & collision : sim::Link(box_).Collisions(ecm)) {
      feel(ecm, collision);
    }
    joint_ = ecm.CreateEntity();
    ecm.CreateComponent(joint_, sim::components::DetachableJoint({lips_, box_, "fixed"}));
    last_velocity_.reset();
    force_ = moment_ = Vector3d::Zero;
    gzmsg << "suction: holding " << sim::scopedName(box_, ecm) << std::endl;
  }

  void drop(sim::EntityComponentManager & ecm, const char * why)
  {
    gzmsg << "suction: " << why << std::endl;
    ecm.RequestRemoveEntity(joint_);
    joint_ = box_ = sim::kNullEntity;
    vacuum_ = std::min(vacuum_, leak_);
  }

  // What the box pulls at the cups with: its weight and inertia, less what else touches it.
  bool carries(const sim::EntityComponentManager & ecm, double dt)
  {
    const sim::Link box(box_);
    const auto inertial = box.WorldInertial(ecm);
    const auto velocity = box.WorldLinearVelocity(ecm, inertial_offset(ecm));
    const auto spin = box.WorldAngularVelocity(ecm);
    if (!inertial || !velocity || !spin) {
      return true;  // known from the next step on
    }
    if (last_velocity_) {
      const double mass = inertial->MassMatrix().Mass();
      const Vector3d middle = inertial->Pose().Pos();
      const auto inertia = inertial->Moi();
      const Vector3d gravity = sim::World(sim::worldEntity(ecm)).Gravity(ecm).value_or(
        Vector3d(0, 0, -9.81));
      Vector3d push = ((*velocity - *last_velocity_) / dt - gravity) * mass;
      Vector3d turn = inertia * ((*spin - last_spin_) / dt) + spin->Cross(inertia * *spin);
      others(ecm, middle, push, turn);
      const Pose3d at = lips(ecm);
      turn -= (at.Pos() - middle).Cross(push);  // now about the middle of the lips
      const double share = 1 - std::exp(-dt / SMOOTH);
      const Vector3d pull = at.Rot().RotateVectorReverse(-push);
      force_ += (pull - force_) * share;
      // Pressed on, the hand itself takes the moment, and the simulator likes to put the whole
      // pressure on one corner of the box. None of that is left when the pull begins. The averaged
      // force tells when: between hand and table the force of a single step jumps by up to 30 N with
      // nothing moving, and boxes that still stood on the table were torn off by such steps.
      const Vector3d peel = force_.Z() > 0 ? at.Rot().RotateVectorReverse(-turn) : Vector3d::Zero;
      moment_ += (peel - moment_) * share;
    }
    last_velocity_ = velocity;
    last_spin_ = *spin;
    return holds(cups_, vacuum_, vec(force_), vec(moment_));
  }

  Vector3d inertial_offset(const sim::EntityComponentManager & ecm) const
  {
    const auto pose = sim::Link(box_).WorldInertialPose(ecm);
    const auto link = sim::Link(box_).WorldPose(ecm);
    return pose && link ? link->Rot().RotateVectorReverse(pose->Pos() - link->Pos()) :
           Vector3d::Zero;
  }

  // Takes off what the table, a neighbour or a hand contributes, so that a box that hangs on
  // something is torn off as well.
  void others(
    const sim::EntityComponentManager & ecm, const Vector3d & middle, Vector3d & push,
    Vector3d & turn) const
  {
    for (const auto & shape : sim::Link(box_).Collisions(ecm)) {
      const auto * contacts = ecm.Component<sim::components::ContactSensorData>(shape);
      if (!contacts) {
        continue;
      }
      for (const auto & contact : contacts->Data().contact()) {
        const bool first = contact.collision1().id() == shape;
        const sim::Entity other = first ? contact.collision2().id() : contact.collision1().id();
        if (ecm.ParentEntity(other) == lips_) {
          continue;
        }
        for (int i = 0; i < std::min(contact.wrench_size(), contact.position_size()); ++i) {
          const auto & wrench = first ? contact.wrench(i).body_1_wrench() :
            contact.wrench(i).body_2_wrench();
          const Vector3d f(wrench.force().x(), wrench.force().y(), wrench.force().z());
          const auto & p = contact.position(i);
          push -= f;
          turn -= (Vector3d(p.x(), p.y(), p.z()) - middle).Cross(f);
        }
      }
    }
  }

  Cups cups_;
  sim::Model model_;
  std::string link_name_;
  Pose3d offset_;
  double full_{0}, leak_{0}, vacuum_{0};
  std::atomic<bool> open_{false};
  sim::Entity lips_{sim::kNullEntity}, box_{sim::kNullEntity}, joint_{sim::kNullEntity};
  std::vector<sim::Entity> lip_collisions_;
  std::optional<Vector3d> last_velocity_;
  Vector3d last_spin_, force_, moment_;
  gz::transport::Node node_;
  gz::transport::Node::Publisher vacuum_topic_;
};

}  // namespace rover_suction

GZ_ADD_PLUGIN(
  rover_suction::Suction, gz::sim::System, rover_suction::Suction::ISystemConfigure,
  rover_suction::Suction::ISystemPreUpdate, rover_suction::Suction::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(rover_suction::Suction, "rover::Suction")
