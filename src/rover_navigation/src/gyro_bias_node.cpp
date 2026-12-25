// imu/data -> imu/unbiased, see gyro_bias.hpp. Works on message stamps, so it needs no clock.
#include <memory>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_navigation/gyro_bias.hpp"
#include "sensor_msgs/msg/imu.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("gyro_bias");
  rover_navigation::GyroBiasParams params;
  params.settle_time = node->declare_parameter("settle_time", params.settle_time);
  params.wheel_still = node->declare_parameter("wheel_still", params.wheel_still);
  params.max_rate = node->declare_parameter("max_rate", params.max_rate);
  params.memory = node->declare_parameter("memory", params.memory);
  rover_navigation::GyroBias filter(params);

  const auto publisher =
    node->create_publisher<sensor_msgs::msg::Imu>("imu/unbiased", rclcpp::SensorDataQoS());
  const auto wheels = node->create_subscription<nav_msgs::msg::Odometry>(
    "wheel/odometry", 10, [&](const nav_msgs::msg::Odometry & msg) {
      filter.wheels(
        msg.twist.twist.linear.x, msg.twist.twist.angular.z,
        rclcpp::Time(msg.header.stamp).seconds());
    });
  const auto imu = node->create_subscription<sensor_msgs::msg::Imu>(
    "imu/data", rclcpp::SensorDataQoS(), [&](sensor_msgs::msg::Imu msg) {
      msg.angular_velocity.z =
        filter.correct(msg.angular_velocity.z, rclcpp::Time(msg.header.stamp).seconds());
      publisher->publish(msg);
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
