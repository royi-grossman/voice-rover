"""Lets one robot at a time into an aisle too narrow for two. The rule is in aisles.py.

Reads the map, and from every robot its place, plan and mission. Tells each mission on
traffic/wait_for whom to wait for; an empty text means go. A robot that stands in an aisle without a
task is waited for only for a while: then the aisle is closed for the planner of the one that waits.
A mission that hears nothing for a few seconds goes on: the collision monitor still keeps the robots
apart then.
"""

from __future__ import annotations

from functools import partial

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from rover_fleet.aisles import LOOK_AHEAD, Aisles, Closures, Traffic, Traveller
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
        self.reach = self.declare_parameter("look_ahead", LOOK_AHEAD).value  # m of the path
        self.traffic = Traffic()
        self.closures = Closures()
        self.shown: dict[str, tuple] = {}  # the closed aisle each planner has been told of
        self.aisles: Aisles | None = None
        self.mapped = -MAP_PERIOD
        self.travellers = {robot: Traveller() for robot in self.robots}
        self.waits: dict[str, str] = {}
        self.orders, self.masks, self.infos = {}, {}, []
        self.say = self.create_publisher(String, "/voice/say", 10)
        self.create_subscription(OccupancyGrid, f"/{self.robots[0]}/map", self.on_map, LATCHED)
        for robot in self.robots:
            self.orders[robot] = self.create_publisher(String, f"/{robot}/traffic/wait_for", 10)
            # A closed aisle is a mask for a KeepoutFilter of this robot's planner.
            topic = f"/{robot}/traffic/closed_mask"
            self.masks[robot] = self.create_publisher(OccupancyGrid, topic, LATCHED)
            info = self.create_publisher(
                CostmapFilterInfo, f"/{robot}/traffic/closed_info", LATCHED
            )
            info.publish(CostmapFilterInfo(filter_mask_topic=topic, multiplier=1.0))
            self.infos.append(info)
            self.show(robot, 0)
            for kind, topic, callback, qos in (
                (PoseStamped, "place_on_map", self.on_place, 10),
                (Path, "plan", self.on_plan, 10),
                (MissionStatus, "mission/status", self.on_status, LATCHED),
            ):
                self.create_subscription(kind, f"/{robot}/{topic}", partial(callback, robot), qos)
        self.create_timer(PERIOD, self.tick)

    def on_map(self, msg: OccupancyGrid) -> None:
        # The aisles are numbered anew each time, so not while one is taken.
        now = self.now()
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
        self.travellers[robot].at = (msg.pose.position.x, msg.pose.position.y)

    def on_plan(self, robot: str, msg: Path) -> None:
        self.travellers[robot].path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def on_status(self, robot: str, msg: MissionStatus) -> None:
        self.travellers[robot].status(self.now(), msg.state in ON_THE_WAY, msg.place)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self) -> None:
        if self.aisles is None:
            return
        now = self.now()
        placed = {name: t for name, t in self.travellers.items() if t.at}
        inside = {name: self.aisles.at(*t.at) for name, t in placed.items()}
        wanted = {
            name: t.look(self.aisles, now, bool(self.waits.get(name)), self.reach)
            for name, t in placed.items()
        }
        waits = self.traffic.step(inside, wanted)
        busy = {name for name, t in placed.items() if t.busy(now)}
        for robot in self.closures.step(now, inside, wanted, waits, busy):
            waits[robot] = ""
            placed[robot].path, placed[robot].wanted = (), 0  # its next plan leads elsewhere
        for robot in placed:
            self.tell_of_closed(robot)
        for robot, other in waits.items():
            if other != self.waits.get(robot, ""):
                self.get_logger().info(
                    f"{robot} waits for {other} at aisle {wanted[robot]}"
                    if other
                    else f"{robot} goes on"
                )
            self.orders[robot].publish(String(data=spoken_name(other) if other else ""))
        self.waits = waits

    def tell_of_closed(self, robot: str) -> None:
        aisle, other = self.closures.closed.get(robot, (0, ""))
        if aisle == self.shown.get(robot, 0):
            return
        self.show(robot, aisle)
        if aisle:
            me, it = spoken_name(robot).capitalize(), spoken_name(other)
            text = f"{me}: {it.capitalize()} is standing in the aisle. I'll try another way."
            self.say.publish(String(data=text))
            self.get_logger().info(f"aisle {aisle} is closed for {robot}, {other} stands in it")
        else:
            self.get_logger().info(f"the aisle is open again for {robot}")

    def show(self, robot: str, aisle: int) -> None:
        """Forbids an aisle to the planner of a robot; 0 opens it again."""
        self.shown[robot] = aisle
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.origin.orientation.w = 1.0
        if aisle:
            cells = np.where(self.aisles.labels == aisle, 100, 0).astype(np.int8)
            grid.info.resolution = self.aisles.resolution
            grid.info.origin.position.x, grid.info.origin.position.y = self.aisles.origin
        else:
            cells = np.zeros((1, 1), np.int8)
            grid.info.resolution = 0.05
        grid.info.height, grid.info.width = cells.shape
        grid.data = cells.ravel().tolist()
        self.masks[robot].publish(grid)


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
