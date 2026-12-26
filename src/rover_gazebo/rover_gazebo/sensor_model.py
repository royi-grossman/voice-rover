"""Turn the simulator's idealised encoder and IMU messages into realistic ones.

Gazebo's DiffDrive integrates the wheel encoders with the exact wheel radius and track width, and
its IMU reports the true orientation. A real robot has neither: this node integrates the encoder
velocities with calibration errors and noise, and drops the IMU orientation.
"""

import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class WheelOdometryModel:
    """Dead reckoning with scale errors and noise proportional to the speed."""

    def __init__(self, linear_scale, angular_scale, linear_noise, angular_noise, seed):
        self.linear_scale = linear_scale
        self.angular_scale = angular_scale
        self.linear_noise = linear_noise
        self.angular_noise = angular_noise
        self.rng = np.random.default_rng(seed)
        self.x = self.y = self.yaw = 0.0

    def update(self, linear: float, angular: float, dt: float) -> tuple[float, float]:
        """Advance the pose and return the velocities the robot believes it has."""
        v = linear * (self.linear_scale + self.linear_noise * self.rng.standard_normal())
        w = angular * (self.angular_scale + self.angular_noise * self.rng.standard_normal())
        middle = self.yaw + w * dt / 2
        self.x += v * math.cos(middle) * dt
        self.y += v * math.sin(middle) * dt
        self.yaw += w * dt
        return v, w


class SensorModel(Node):
    def __init__(self):
        super().__init__("sensor_model")
        self.model = WheelOdometryModel(
            linear_scale=self.declare_parameter("linear_scale", 1.02).value,
            angular_scale=self.declare_parameter("angular_scale", 0.97).value,
            linear_noise=self.declare_parameter("linear_noise", 0.02).value,
            angular_noise=self.declare_parameter("angular_noise", 0.04).value,
            seed=self.declare_parameter("seed", 1).value,
        )
        self.last_stamp = None
        self.odom_pub = self.create_publisher(Odometry, "wheel/odometry", 10)
        self.imu_pub = self.create_publisher(Imu, "imu/data", qos_profile_sensor_data)
        self.create_subscription(Odometry, "sim/wheel_odometry", self.on_odometry, 10)
        self.create_subscription(Imu, "sim/imu", self.on_imu, qos_profile_sensor_data)

    def on_odometry(self, msg: Odometry):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.last_stamp is None else max(stamp - self.last_stamp, 0.0)
        self.last_stamp = stamp
        v, w = self.model.update(msg.twist.twist.linear.x, msg.twist.twist.angular.z, dt)

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = "odom"
        out.child_frame_id = "base_footprint"
        out.pose.pose.position.x = self.model.x
        out.pose.pose.position.y = self.model.y
        out.pose.pose.orientation.z = math.sin(self.model.yaw / 2)
        out.pose.pose.orientation.w = math.cos(self.model.yaw / 2)
        out.twist.twist.linear.x = v
        out.twist.twist.angular.z = w
        for i, variance in ((0, 0.002), (7, 0.001), (35, 0.02)):
            out.twist.covariance[i] = variance
            out.pose.covariance[i] = variance * 10
        self.odom_pub.publish(out)

    def on_imu(self, msg: Imu):
        msg.orientation.x = msg.orientation.y = msg.orientation.z = 0.0
        msg.orientation.w = 1.0
        msg.orientation_covariance[0] = -1.0  # "no orientation estimate", see sensor_msgs/Imu
        for i in (0, 4, 8):
            msg.angular_velocity_covariance[i] = 2e-5
            msg.linear_acceleration_covariance[i] = 1e-3
        self.imu_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SensorModel()
    executor = EventsExecutor()  # less than half the cost per message, see DESIGN.md
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
