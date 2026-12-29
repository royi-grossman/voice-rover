// camera/points_raw -> camera/points: the depth camera's points without those on the robot itself or on
// the box it holds, and no picture at all while the camera's motor turns it. Points taken out are
// NaN, so that the picture keeps its rows and columns.
#include <cmath>
#include <cstring>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rover_interfaces/msg/arm_state.hpp"
#include "rover_sensors/head.hpp"
#include "rover_sensors/own_body.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "urdf/model.h"

namespace
{

using sensor_msgs::msg::JointState;
using sensor_msgs::msg::PointCloud2;

class DepthFilterNode : public rclcpp::Node
{
public:
  DepthFilterNode()
  : Node("depth_filter"), joint_(declare_parameter("joint", "camera_tilt_joint")),
    padding_(declare_parameter("padding", 0.025)), buffer_(get_clock()), listener_(buffer_, this)
  {
    // The box between the fingers: half sizes, and its middle ahead of arm_tcp.
    const auto box = declare_parameter("box", std::vector<double>{0.045, 0.045, 0.06});
    const double ahead = declare_parameter("box_ahead", 0.018);
    box_.carrier = "arm_tcp";
    box_.pose = tf2::Transform(tf2::Quaternion::getIdentity(), {0.0, 0.0, ahead});
    box_.x = box.at(0) + padding_, box_.y = box.at(1) + padding_, box_.z = box.at(2) + padding_;
    publisher_ = create_publisher<PointCloud2>("camera/points", rclcpp::SensorDataQoS());
    description_ = create_subscription<std_msgs::msg::String>(
      "robot_description", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::String & msg) {
        urdf::Model model;
        if (model.initString(msg.data)) {
          body_ = rover_sensors::solids(model, "base_footprint", padding_, false);
        }
      });
    arm_ = create_subscription<rover_interfaces::msg::ArmState>(
      "arm/state", rclcpp::QoS(1).transient_local(),
      [this](const rover_interfaces::msg::ArmState & msg) {holding_ = !msg.holding.empty();});
    joints_ = create_subscription<JointState>(
      "joint_states", rclcpp::SensorDataQoS(), [this](const JointState & msg) {
        for (std::size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
          if (msg.name[i] == joint_) {
            head_.report(rclcpp::Time(msg.header.stamp).seconds(), msg.position[i]);
          }
        }
        work();
      });
    clouds_ = create_subscription<PointCloud2>(
      "camera/points_raw", rclcpp::SensorDataQoS(), [this](PointCloud2::ConstSharedPtr cloud) {
        waiting_.push_back(std::move(cloud));
        if (waiting_.size() > 3) {waiting_.pop_front();}
        work();
      });
  }

private:
  /// The pictures up to the time the head has reported for.
  void work()
  {
    while (!waiting_.empty()) {
      const double time = rclcpp::Time(waiting_.front()->header.stamp).seconds();
      if (time > head_.newest()) {
        if (time > head_.newest() + 5.0) {waiting_.pop_front();}  // the clock was set back
        return;
      }
      if (head_.still(time)) {filter(*waiting_.front());}
      waiting_.pop_front();
    }
  }

  void filter(const PointCloud2 & cloud)
  {
    auto body = body_;
    if (holding_) {body.push_back(box_);}
    const auto stamp = tf2_ros::fromMsg(cloud.header.stamp);
    const auto carrier = [&](const std::string & link) {
        const auto then = lookup(cloud.header.frame_id, link, stamp);
        return then ? then : lookup(cloud.header.frame_id, link, tf2::TimePointZero);
      };
    if (body.empty() || !own_.place(body, carrier)) {return;}

    auto out = std::make_unique<PointCloud2>();
    out->header = cloud.header;
    sensor_msgs::PointCloud2Modifier modifier(*out);
    // Without padding: 12 bytes a point instead of 32, and every reader looks for x, y and z by name.
    modifier.setPointCloud2Fields(
      3, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
      sensor_msgs::msg::PointField::FLOAT32, "z", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(static_cast<std::size_t>(cloud.width) * cloud.height);
    out->width = cloud.width;
    out->height = cloud.height;
    out->row_step = cloud.width * out->point_step;
    out->is_dense = false;
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    constexpr float kNothing = std::numeric_limits<float>::quiet_NaN();
    auto * target = reinterpret_cast<float *>(out->data.data());
    for (; x != x.end(); ++x, ++y, ++z, target += 3) {
      const bool good = std::isfinite(*x) && !own_.holds(*x, *y, *z);
      target[0] = good ? *x : kNothing;
      target[1] = good ? *y : kNothing;
      target[2] = good ? *z : kNothing;
    }
    publisher_->publish(std::move(out));
  }

  std::optional<tf2::Transform> lookup(
    const std::string & to, const std::string & from, const tf2::TimePoint & time)
  {
    try {
      tf2::Transform result;
      tf2::fromMsg(buffer_.lookupTransform(to, from, time).transform, result);
      return result;
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  std::string joint_;
  double padding_;
  rover_sensors::Stillness head_;
  std::vector<rover_sensors::Solid> body_;
  rover_sensors::Solid box_;
  bool holding_{false};
  rover_sensors::OwnBody own_;
  std::deque<PointCloud2::ConstSharedPtr> waiting_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  rclcpp::Publisher<PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_;
  rclcpp::Subscription<rover_interfaces::msg::ArmState>::SharedPtr arm_;
  rclcpp::Subscription<JointState>::SharedPtr joints_;
  rclcpp::Subscription<PointCloud2>::SharedPtr clouds_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DepthFilterNode>());
  rclcpp::shutdown();
  return 0;
}
