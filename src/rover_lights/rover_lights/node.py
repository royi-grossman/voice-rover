"""Shows the mission state on the robot's lamps.

On a real robot this would drive a LED strip. Here it asks the simulator to colour the lamps, which
is the one thing it tells Gazebo; it reads nothing from it.
"""

from __future__ import annotations

import subprocess
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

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
        self._world = self.declare_parameter("world", "warehouse").value
        self._wanted = core.lamps(0)
        self._shown: dict = {}
        self._changed = threading.Event()
        self._changed.set()
        self.create_subscription(MissionStatus, "mission/status", self._on_status, LATCHED)
        # The command line tool takes a moment: not in the executor's thread.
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
        command = [
            "gz",
            "service",
            "-s",
            f"/world/{self._world}/visual_config",
            "--reqtype",
            "gz.msgs.Visual",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            "3000",
            "--req",
            core.request(lamp, colour),
        ]
        try:
            done = subprocess.run(command, capture_output=True, text=True, timeout=10)
        except (OSError, subprocess.TimeoutExpired) as error:
            self.get_logger().warning(f"lamps: {type(error).__name__}", once=True)
            return False
        return "data: true" in done.stdout


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = LightsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
