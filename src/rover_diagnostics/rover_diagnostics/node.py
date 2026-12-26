"""Publishes sensor rates, missing nodes, the state of Nav2 and the load on /diagnostics.

diagnostic_aggregator sorts them by the part of the robot, see config/aggregator.yaml.
"""

from __future__ import annotations

from functools import partial
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from diagnostic_updater import Updater
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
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
        arm = self.declare_parameter("arm", False).value
        for name, expected in (core.NODES | (core.ARM_NODES if arm else {})).items():
            self._updater.add(name, partial(self._nodes, expected))
        self._controllers: dict[str, str] | None = None
        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_report, 10)
        self._updater.add("Wheel controllers", partial(self._active, core.WHEEL_CONTROLLERS))
        if arm:
            self._updater.add("Arm controllers", partial(self._active, core.ARM_CONTROLLERS))
        self._updater.add("Computer", self._computer)
        self._updater.add("Navigation", self._navigation)
        self._servers = core.Servers()
        self._navigation_level = core.WARN
        self._questions = {
            name: [self.create_client(GetState, f"{name}/get_state"), None] for name in core.NAV2
        }
        # Wall time, like Nav2's own heartbeats.
        self.create_timer(1.0, self._ask_servers, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _ask_servers(self) -> None:
        for name, (client, pending) in self._questions.items():
            again = self._servers.asked(name)
            if pending is not None and not again:
                continue
            if pending is not None:
                client.remove_pending_request(pending)
            self._questions[name][1] = client.call_async(GetState.Request())
            self._questions[name][1].add_done_callback(partial(self._on_state, name))
        level = self._servers.level()[0]
        if level != self._navigation_level:  # news that cannot wait for the next report
            self._navigation_level = level
            self._updater.force_update()

    def _on_state(self, name: str, future) -> None:
        if future.cancelled() or future.exception():
            return
        self._servers.answered(name, future.result().current_state.label)
        self._questions[name][1] = None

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

    def _nodes(self, expected: tuple[str, ...], status):
        status.summary(*_level(core.nodes_level(self.get_node_names(), expected)))
        return status

    def _on_report(self, msg: DiagnosticArray) -> None:
        for status in msg.status:
            if status.name == "controller_manager: Controllers Activity":
                self._controllers = {
                    v.key.removesuffix(".state"): v.value
                    for v in status.values
                    if v.key.endswith(".state")
                }

    def _active(self, expected: tuple[str, ...], status):
        status.summary(*_level(core.controllers_level(self._controllers, expected)))
        return status

    def _navigation(self, status):
        status.summary(*_level(self._servers.level()))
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
