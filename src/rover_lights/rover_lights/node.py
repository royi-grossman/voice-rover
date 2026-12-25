"""Shows people nearby what the robot is doing and about to do, on its lamps.

It publishes what the lamps should show, the way it would feed a driver of LED strips. In the
simulator a node of the simulator's side stands in for that driver.
"""

from __future__ import annotations

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA

from rover_interfaces.msg import MissionStatus
from rover_lights import core

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class LightsNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("lights", **kwargs)
        self._strips = self.create_publisher(ColorRGBA, "lights/strips", LATCHED)
        self._headlamps = self.create_publisher(ColorRGBA, "lights/headlamps", LATCHED)
        self._shown = None
        self._show(core.lamps(0))
        self.create_subscription(MissionStatus, "mission/status", self._on_status, LATCHED)

    def _on_status(self, msg: MissionStatus) -> None:
        self._show(core.lamps(msg.state))

    def _show(self, wanted) -> None:
        if wanted == self._shown:  # the status is repeated
            return
        self._shown = wanted
        for publisher, (r, g, b) in zip((self._strips, self._headlamps), wanted, strict=True):
            publisher.publish(ColorRGBA(r=r, g=g, b=b, a=1.0))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LightsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
