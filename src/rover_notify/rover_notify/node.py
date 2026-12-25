"""Posts to a webhook when a mission ends or the robot is stuck. Does nothing without an address."""

from __future__ import annotations

import os
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from rover_interfaces.msg import MissionStatus
from rover_notify import core

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class NotifyNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("notify", **kwargs)
        url = self.declare_parameter("url", os.environ.get("ROVER_WEBHOOK_URL", "")).value
        self._watch = core.Watch(
            self.declare_parameter("stuck_after", 60.0).value,
            self.declare_parameter("stuck_radius", 0.3).value,
        )
        self._sender = None
        if not url:
            self.get_logger().info("notifications are off: ROVER_WEBHOOK_URL is not set")
            return
        if not core.valid(url):
            self.get_logger().error("notifications are off: not an http or https address")
            return
        self._sender = core.Sender(url, self.get_logger().info)
        self.create_subscription(MissionStatus, "mission/status", self._on_status, LATCHED)
        self.create_subscription(Odometry, "odometry/filtered", self._on_odometry, 10)

    def _on_status(self, msg: MissionStatus) -> None:
        self._tell(self._watch.status(msg.state, msg.place, msg.detail))

    def _on_odometry(self, msg: Odometry) -> None:
        position = msg.pose.pose.position
        now = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        self._tell(self._watch.position(position.x, position.y, now))

    def _tell(self, event: dict | None) -> None:
        if event and self._sender:
            self._sender.send({"robot": "voice-rover (simulated)", "time": time.time(), **event})


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = NotifyNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
