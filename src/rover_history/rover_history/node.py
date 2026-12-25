"""Records every command and mission, and publishes the recent ones for the console."""

from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from rover_history import core
from rover_interfaces.msg import MissionStatus, VoiceCommand

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class HistoryNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("history", **kwargs)
        default = os.environ.get("ROVER_HISTORY_DB", "~/.ros/rover_history.db")
        path = Path(self.declare_parameter("database", default).value).expanduser()
        path.parent.mkdir(parents=True, exist_ok=True)
        self._history = core.History(str(path))
        self._odometry: tuple[float, float] | None = None
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._list = self.create_publisher(String, "history/list", LATCHED)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10)
        self.create_subscription(MissionStatus, "mission/status", self._on_status, LATCHED)
        self.create_subscription(Odometry, "odometry/filtered", self._on_odometry, 10)
        self.create_timer(0.5, self._where)
        self.create_timer(3.0, self._refresh)
        self.get_logger().info(f"history in {path}")
        self._publish()

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_command(self, msg: VoiceCommand) -> None:
        self._history.command(
            msg.transcript, msg.action, msg.place, msg.confidence, self._now(), time.time()
        )
        self._publish()

    def _on_status(self, msg: MissionStatus) -> None:
        if self._history.status(msg.state, msg.place, self._now(), time.time()):
            self._publish()

    def _on_odometry(self, msg: Odometry) -> None:
        # Summed in the odometry frame: corrections of the map must not count as driving.
        here = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self._odometry is not None:
            self._history.drove(math.dist(self._odometry, here))
        self._odometry = here

    def _where(self) -> None:
        try:
            found = self._buffer.lookup_transform("map", "base_footprint", Time())
        except TransformException:
            return
        self._history.at(found.transform.translation.x, found.transform.translation.y)

    def _refresh(self) -> None:
        if self._history.busy:
            self._history.save(self._now())
            self._publish()

    def _publish(self) -> None:
        self._list.publish(String(data=json.dumps(self._history.recent())))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = HistoryNode()
    executor = EventsExecutor()  # less than half the cost per message, see DESIGN.md
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
