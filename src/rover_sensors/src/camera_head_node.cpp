// Turns the camera to the view that is asked for on camera_head/look ("driving", "down"), and says on
// camera_head/state which way it looks. Who wants another view than "driving" asks again and again.
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_interfaces/msg/camera_head.hpp"
#include "rover_sensors/head.hpp"
#include "rover_sensors/own_body.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "urdf/model.h"

namespace
{

using rover_interfaces::msg::CameraHead;
using sensor_msgs::msg::JointState;
using trajectory_msgs::msg::JointTrajectory;

class CameraHeadNode : public rclcpp::Node
{
public:
  CameraHeadNode()
  : Node("camera_head"), views_(load_views())
  {
    joint_ = declare_parameter("joint", "camera_tilt_joint");
    speed_ = declare_parameter("speed", 1.4);
    acceleration_ = declare_parameter("acceleration", 8.0);
    command_ = create_publisher<JointTrajectory>("head_controller/joint_trajectory", 1);
    state_ = create_publisher<CameraHead>("camera_head/state", rclcpp::QoS(1).transient_local());
    asked_ = create_subscription<std_msgs::msg::String>(
      "camera_head/look", 5, [this](const std_msgs::msg::String & msg) {
        if (!views_.ask(msg.data, now().seconds())) {
          RCLCPP_WARN(get_logger(), "there is no view \"%s\"", msg.data.c_str());
        }
        turn();
      });
    description_ = create_subscription<std_msgs::msg::String>(
      "robot_description", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::String & msg) {find_axis(msg.data);});
    joints_ = create_subscription<JointState>(
      "joint_states", rclcpp::SensorDataQoS(), [this](const JointState & msg) {
        for (std::size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
          if (msg.name[i] == joint_) {
            head_.report(rclcpp::Time(msg.header.stamp).seconds(), msg.position[i]);
            turn();
            report();
          }
        }
      });
  }

private:
  static constexpr double kThere = 0.01;   // rad
  static constexpr double kAgain = 1.0;    // s after a turn should have ended

  rover_sensors::Views load_views()
  {
    std::map<std::string, double> tilts;
    for (const auto & [name, tilt] : {std::pair{"driving", 0.349}, std::pair{"down", 0.698}}) {
      tilts[name] = declare_parameter(std::string("views.") + name, tilt);
    }
    return {tilts, "driving", declare_parameter("hold", 2.0)};
  }

  /// Where the head turns, from the robot's model.
  void find_axis(const std::string & description)
  {
    urdf::Model model;
    if (!model.initString(description)) {return;}
    tf2::Transform pose = tf2::Transform::getIdentity();
    for (auto joint = model.getJoint(joint_); joint; ) {
      pose = rover_sensors::to_tf(joint->parent_to_joint_origin_transform) * pose;
      const auto parent = model.getLink(joint->parent_link_name);
      joint = parent ? parent->parent_joint : nullptr;
    }
    axis_ = pose;
  }

  /// Commands the wanted view unless the head is there or on its way.
  void turn()
  {
    if (head_.newest() < 0.0 || !axis_) {return;}
    const double time = now().seconds();
    const std::string & view = views_.wanted(time);
    const double tilt = views_.tilt(view);
    const double angle = tilt - head_.position();
    const bool on_its_way = view == view_ && time < due_ + kAgain && time >= due_ - 10.0;
    if (on_its_way || (view == view_ && std::abs(angle) < kThere)) {return;}
    view_ = view;
    const double duration = rover_sensors::turn_time(angle, speed_, acceleration_);
    due_ = time + duration;
    JointTrajectory trajectory;
    trajectory.joint_names = {joint_};
    trajectory.points.resize(1);
    trajectory.points[0].positions = {tilt};
    trajectory.points[0].velocities = {0.0};
    trajectory.points[0].time_from_start = rclcpp::Duration::from_seconds(duration);
    command_->publish(trajectory);
    if (std::abs(angle) >= kThere) {say(true, time);}
  }

  /// Says that the head has come to rest where it should be.
  void report()
  {
    if (view_.empty() || std::abs(views_.tilt(view_) - head_.position()) >= kThere) {return;}
    if (said_ && !said_->moving && said_->view == view_ &&
      rclcpp::Time(said_->header.stamp).seconds() <= head_.newest() &&
      std::abs(said_->tilt - head_.position()) < rover_sensors::Stillness::kStep)
    {
      return;
    }
    if (head_.still(head_.newest())) {say(false, head_.since());}
  }

  void say(bool moving, double since)
  {
    CameraHead msg;
    msg.header.stamp = rclcpp::Time(static_cast<int64_t>(since * 1e9));
    msg.header.frame_id = "base_footprint";
    msg.moving = moving;
    msg.view = view_;
    msg.tilt = head_.position();
    tf2::Quaternion turned;
    turned.setRPY(0.0, msg.tilt, 0.0);
    const tf2::Transform pose = *axis_ * tf2::Transform(turned);
    msg.pose.position.x = pose.getOrigin().x();
    msg.pose.position.y = pose.getOrigin().y();
    msg.pose.position.z = pose.getOrigin().z();
    msg.pose.orientation.x = pose.getRotation().x();
    msg.pose.orientation.y = pose.getRotation().y();
    msg.pose.orientation.z = pose.getRotation().z();
    msg.pose.orientation.w = pose.getRotation().w();
    state_->publish(msg);
    said_ = msg;
  }

  rover_sensors::Views views_;
  rover_sensors::Stillness head_;
  std::string joint_;
  double speed_{1.4};
  double acceleration_{8.0};
  std::string view_;   ///< Commanded last.
  double due_{0.0};    ///< When that turn ends.
  std::optional<CameraHead> said_;
  std::optional<tf2::Transform> axis_;  ///< In base_footprint, with the camera level.
  rclcpp::Publisher<JointTrajectory>::SharedPtr command_;
  rclcpp::Publisher<CameraHead>::SharedPtr state_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr asked_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_;
  rclcpp::Subscription<JointState>::SharedPtr joints_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraHeadNode>());
  rclcpp::shutdown();
  return 0;
}
