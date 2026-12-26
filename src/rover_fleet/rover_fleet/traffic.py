"""Lets one robot at a time into an aisle too narrow for two. The rule is in aisles.py.

Reads the map, and from every robot its place, plan and mission. Tells each mission on
traffic/wait_for whom to wait for; an empty text means go. A mission that hears nothing for a few
seconds goes on: the collision monitor still keeps the robots apart then.
"""

from __future__ import annotations

from functools import partial

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from rover_fleet.aisles import Aisles, Traffic
from rover_fleet.orders import ROBOTS, spoken_name
from rover_interfaces.msg import MissionStatus

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
PERIOD = 0.25  # s
MAP_PERIOD = 10.0  # s between two looks for aisles
ON_THE_WAY = (MissionStatus.NAVIGATING, MissionStatus.EXPLORING)


class TrafficNode(Node):
    def __init__(self) -> None:
        super().__init__("traffic")
        self.robots = self.declare_parameter("robots", list(ROBOTS)).value
        self.traffic = Traffic()
        self.aisles: Aisles | None = None
        self.mapped = -MAP_PERIOD
        self.at: dict[str, tuple[float, float]] = {}
        self.paths: dict[str, list] = {}
        self.driving: dict[str, bool] = {}
        self.wanted: dict[str, int] = {}
        self.waits: dict[str, str] = {}
        self.orders = {}
        self.create_subscription(OccupancyGrid, f"/{self.robots[0]}/map", self.on_map, LATCHED)
        for robot in self.robots:
            self.orders[robot] = self.create_publisher(String, f"/{robot}/traffic/wait_for", 10)
            for kind, topic, callback, qos in (
                (PoseStamped, "place_on_map", self.on_place, 10),
                (Path, "plan", self.on_plan, 10),
                (MissionStatus, "mission/status", self.on_status, LATCHED),
            ):
                self.create_subscription(kind, f"/{robot}/{topic}", partial(callback, robot), qos)
        self.create_timer(PERIOD, self.tick)

    def on_map(self, msg: OccupancyGrid) -> None:
        # The aisles are numbered anew each time, so not while one is taken.
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.traffic.owners or now - self.mapped < MAP_PERIOD:
            return
        self.mapped = now
        info = msg.info
        cells = np.array(msg.data, np.int8).reshape(info.height, info.width)
        origin = (info.origin.position.x, info.origin.position.y)
        before = self.aisles.count if self.aisles else None
        self.aisles = Aisles(cells, info.resolution, origin)
        if self.aisles.count != before:
            self.get_logger().info(f"{self.aisles.count} narrow aisles in the map")

    def on_place(self, robot: str, msg: PoseStamped) -> None:
        self.at[robot] = (msg.pose.position.x, msg.pose.position.y)

    def on_plan(self, robot: str, msg: Path) -> None:
        self.paths[robot] = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def on_status(self, robot: str, msg: MissionStatus) -> None:
        self.driving[robot] = msg.state in ON_THE_WAY
        if not self.driving[robot]:
            self.paths.pop(robot, None)

    def tick(self) -> None:
        if self.aisles is None:
            return
        inside = {robot: self.aisles.at(*at) for robot, at in self.at.items()}
        for robot, at in self.at.items():
            if not self.driving.get(robot):
                self.wanted[robot] = 0
            elif not self.waits.get(robot):  # a robot that waits has no plan, but still wants in
                self.wanted[robot] = self.aisles.ahead(*at, self.paths.get(robot, ()))
        waits = self.traffic.step(inside, self.wanted)
        for robot, other in waits.items():
            if other != self.waits.get(robot, ""):
                self.get_logger().info(
                    f"{robot} waits for {other} at aisle {self.wanted[robot]}"
                    if other
                    else f"{robot} goes on"
                )
            self.orders[robot].publish(String(data=spoken_name(other) if other else ""))
        self.waits = waits


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = TrafficNode()
    executor = EventsExecutor()  # less than half the cost per message, see DESIGN.md
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
