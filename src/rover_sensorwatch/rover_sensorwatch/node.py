"""Listens to the sensors and applies the rule of core.py.

/sensors/blind (std_msgs/Bool, latched) holds the mission while the robot must stand;
/speed_limit (nav2_msgs/SpeedLimit) slows Nav2 while it may go on. The collision monitor stops the
base by itself when the lidar or the depth camera are silent; this adds the words, the waiting and
the carrying on.
"""

import rclpy
from nav2_msgs.msg import SpeedLimit
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Imu, LaserScan, PointCloud2
from std_msgs.msg import Bool, String

from rover_sensorwatch import core

TOPICS = {
    "lidar": (LaserScan, "scan"),
    "depth camera": (PointCloud2, "camera/points"),
    "camera": (CameraInfo, "camera/camera_info"),
    "IMU": (Imu, "imu/data"),
}
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class SensorWatch(Node):
    def __init__(self):
        super().__init__("sensor_watch")
        self.slow_speed = self.declare_parameter("slow_speed", 0.15).value  # m/s
        self.watch = core.Watch()
        self.limited = False
        for name, (kind, topic) in TOPICS.items():
            # raw: nothing is decoded, only the arrival counts.
            self.create_subscription(
                kind,
                topic,
                lambda _, name=name: self.watch.heard(name, self.now()),
                qos_profile_sensor_data,
                raw=True,
            )
        self.blind = self.create_publisher(Bool, "sensors/blind", LATCHED)
        self.limit = self.create_publisher(SpeedLimit, "speed_limit", 10)
        self.voice = self.create_publisher(String, "voice/say", 10)
        self.blind.publish(Bool(data=False))
        self.create_timer(0.1, self.tick)
        self.create_timer(1.0, self.repeat_limit)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        lost, back = self.watch.check(self.now())
        if not (lost or back):
            return
        rule = self.watch.rule()
        self.blind.publish(Bool(data=rule == core.STOP))
        for sentence in core.report(lost, back, rule):
            self.get_logger().info(f"say: {sentence}")
            self.voice.publish(String(data=sentence))
        if rule:
            self.limited = True
        elif self.limited:
            self.limited = False
            self.publish_limit(0.0)  # no limit
        self.repeat_limit()

    def repeat_limit(self):
        # Again and again while it lasts: the slow zones publish on the same topic.
        if self.limited:
            self.publish_limit(self.slow_speed)

    def publish_limit(self, speed: float):
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.speed_limit = speed
        self.limit.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SensorWatch()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
