// cmd_vel (Twist, what Nav2's collision monitor lets through) -> the wheel controller's TwistStamped.
// The stamp stays zero: the controller then takes the time of arrival, and its timeout counts from
// there. Nothing is repeated here, so when the commands end, the wheels stop.
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("command_stamper");
  const auto publisher = node->create_publisher<geometry_msgs::msg::TwistStamped>(
    "wheel_controller/cmd_vel", rclcpp::SystemDefaultsQoS());
  const auto commands = node->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", 1, [&](const geometry_msgs::msg::Twist & msg) {
      geometry_msgs::msg::TwistStamped stamped;
      stamped.header.frame_id = "base_footprint";
      stamped.twist = msg;
      publisher->publish(stamped);
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
