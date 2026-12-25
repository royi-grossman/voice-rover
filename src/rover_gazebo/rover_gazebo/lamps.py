"""Colour the robot's lamps in the simulator: the stand-in for a LED strip driver.

Listens to lights/strips and lights/headlamps and asks Gazebo to colour the lamps' visuals. It only
writes to the simulator; nothing is read from it, and nothing of it reaches ROS.
"""

from __future__ import annotations

import threading

import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.visual_pb2 import Visual
from gz.transport13 import Node as GzNode
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
# The links of rover.urdf.xacro, by topic.
LAMPS = {
    "strips": ("status_left", "status_right", "status_rear"),
    "headlamps": ("headlamp_left", "headlamp_right"),
}
SERVICE = "/world/warehouse/visual_config"


def request(lamp: str, colour: tuple[float, float, float]) -> Visual:
    """The lamp is its own link with one visual, addressed by both names."""
    visual = Visual(name=f"{lamp}_link_visual", parent_name=f"{lamp}_link")
    for part in (visual.material.ambient, visual.material.diffuse, visual.material.emissive):
        part.r, part.g, part.b = colour
        part.a = 1.0
    return visual


class LampsNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("lamps", **kwargs)
        self._gz = GzNode()
        self._wanted: dict[str, tuple] = {}
        self._shown: dict[str, tuple] = {}
        self._changed = threading.Event()
        for topic, lamps in LAMPS.items():
            self.create_subscription(
                ColorRGBA,
                f"lights/{topic}",
                lambda msg, lamps=lamps: self._on_colour(lamps, (msg.r, msg.g, msg.b)),
                LATCHED,
            )
        # A request waits for the simulator: not in the executor's thread.
        threading.Thread(target=self._apply, daemon=True).start()

    def _on_colour(self, lamps: tuple[str, ...], colour: tuple) -> None:
        for lamp in lamps:
            self._wanted[lamp] = colour
        self._changed.set()

    def _apply(self) -> None:
        while rclpy.ok():
            # Again every few seconds until it has worked: the robot may not be spawned yet.
            self._changed.wait(timeout=5.0)
            self._changed.clear()
            for lamp, colour in list(self._wanted.items()):
                if self._shown.get(lamp) != colour:
                    answered, reply = self._gz.request(
                        SERVICE, request(lamp, colour), Visual, Boolean, 1000
                    )
                    if answered and reply.data:
                        self._shown[lamp] = colour


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LampsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
