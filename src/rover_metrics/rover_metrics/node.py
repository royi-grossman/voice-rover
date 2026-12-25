"""Serves the robot's numbers on http://127.0.0.1:9464/metrics for Prometheus."""

from __future__ import annotations

import os

import rclpy
from nav_msgs.msg import Odometry
from prometheus_client import start_http_server
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, LaserScan

from rover_interfaces.msg import MissionStatus, VoiceCommand
from rover_metrics import core

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class MetricsNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("metrics", **kwargs)
        self._metrics = core.Metrics()
        port = self.declare_parameter("port", 9464).value
        address = self.declare_parameter(
            "address", os.environ.get("ROVER_METRICS_ADDRESS", "127.0.0.1")
        ).value
        try:
            start_http_server(port, addr=address, registry=self._metrics.registry)
        except OSError as error:
            self.get_logger().error(f"no metrics, port {port} is not free: {error}")
            return
        m = self._metrics
        self.create_subscription(MissionStatus, "mission/status", self._on_status, LATCHED)
        self.create_subscription(Odometry, "odometry/filtered", self._on_odometry, 10)
        self.create_subscription(VoiceCommand, "voice/command", lambda _: m.commands.inc(), 10)
        # raw: only counted, so the scan is never unpacked.
        self.create_subscription(
            LaserScan, "scan", lambda _: m.scans.inc(), qos_profile_sensor_data, raw=True
        )
        self.create_subscription(BatteryState, "battery_state", self._on_battery, 10)

    def _on_status(self, msg: MissionStatus) -> None:
        self._metrics.status(msg.state, msg.distance_remaining)

    def _on_odometry(self, msg: Odometry) -> None:
        self._metrics.position(msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _on_battery(self, msg: BatteryState) -> None:
        self._metrics.battery.set(msg.percentage)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = MetricsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
