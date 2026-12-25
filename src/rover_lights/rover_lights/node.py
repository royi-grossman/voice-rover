"""Shows people nearby what the robot is doing and about to do, on its lamps.

On a real robot this would drive a LED strip. Here it asks the simulator to colour the lamps, which
is the one thing it tells Gazebo; it reads nothing from it.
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

from rover_interfaces.msg import MissionStatus
from rover_lights import core, visual

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class LightsNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("lights", **kwargs)
        self._world = self.declare_parameter("world", "warehouse").value
        self._wanted = core.lamps(0)
        self._shown: dict = {}
        self._gz = GzNode()
        self._changed = threading.Event()
        self._changed.set()
        self.create_subscription(MissionStatus, "mission/status", self._on_status, LATCHED)
        # A request waits for the simulator: not in the executor's thread.
        threading.Thread(target=self._apply, daemon=True).start()

    def _on_status(self, msg: MissionStatus) -> None:
        wanted = core.lamps(msg.state)
        if wanted != self._wanted:
            self._wanted = wanted
            self._changed.set()

    def _apply(self) -> None:
        while rclpy.ok():
            # Again every few seconds until it has worked: the robot may not be spawned yet.
            self._changed.wait(timeout=5.0)
            self._changed.clear()
            for lamp, colour in self._wanted.items():
                if self._shown.get(lamp) != colour and self._set(lamp, colour):
                    self._shown[lamp] = colour

    def _set(self, lamp: str, colour) -> bool:
        answered, reply = self._gz.request(
            f"/world/{self._world}/visual_config",
            visual.message(Visual(), lamp, colour),
            Visual,
            Boolean,
            1000,
        )
        return answered and reply.data


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LightsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
