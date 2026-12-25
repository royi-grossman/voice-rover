"""Publishes sensor rates, missing nodes and the computer's load on /diagnostics."""

from __future__ import annotations

from functools import partial
from pathlib import Path

import rclpy
from diagnostic_updater import Updater
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan

from rover_diagnostics import core

TYPES = {"LaserScan": LaserScan, "Imu": Imu, "Odometry": Odometry, "Image": Image}


def first_line(path: str) -> str:
    return Path(path).read_text().splitlines()[0]


class DiagnosticsNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("diagnostics", **kwargs)
        self._counts = dict.fromkeys(core.SENSORS, 0)
        self._since = dict.fromkeys(core.SENSORS, self._now())
        self._stat = first_line("/proc/stat")
        self._updater = Updater(self, period=2.0)
        self._updater.setHardwareID("voice-rover (simulated)")
        for name, (topic, kind, expected) in core.SENSORS.items():
            # raw: only counted, so the image is never unpacked.
            self.create_subscription(
                TYPES[kind], topic, partial(self._count, name), qos_profile_sensor_data, raw=True
            )
            self._updater.add(name, partial(self._sensor, name, expected))
        self._updater.add("Nodes", self._nodes)
        self._updater.add("Computer", self._computer)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _count(self, name: str, _message: bytes) -> None:
        self._counts[name] += 1

    def _sensor(self, name: str, expected: float, status):
        now = self._now()
        elapsed = now - self._since[name]
        if elapsed > 0.5:
            status.summary(*_level(core.rate_level(self._counts[name] / elapsed, expected)))
            self._counts[name], self._since[name] = 0, now
        else:
            status.summary(*_level((core.OK, "measuring")))
        return status

    def _nodes(self, status):
        status.summary(*_level(core.nodes_level(self.get_node_names())))
        return status

    def _computer(self, status):
        before, self._stat = self._stat, first_line("/proc/stat")
        memory = core.memory_percent(Path("/proc/meminfo").read_text())
        status.summary(*_level(core.load_level(core.cpu_percent(before, self._stat), memory)))
        return status


def _level(judged: tuple[int, str]) -> tuple[bytes, str]:
    return bytes([judged[0]]), judged[1]


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = DiagnosticsNode()
    executor = EventsExecutor()  # less than half the cost per message, see DESIGN.md
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
