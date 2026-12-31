"""Lets one robot at a time into an aisle too narrow for two. The rule is in aisles.py.

Reads the map, and from every robot its place, plan and mission. Tells each mission on
traffic/wait_for whom to wait for; an empty text means go. A robot that stands in an aisle without a
task is waited for only for a while: then the aisle is closed for the planner of the one that waits.
The aisles are looked for in the saved map all robots start on, before anybody drives. The maps a
robot draws before it has loaded that one show a few metres and hardly any aisle. /fleet/ready
says when every robot has the saved map and its places; before that the dispatcher sends nobody off.

Robots that explore a building nobody knows have no saved map yet: until then the aisles are looked
for in the map they draw together (/fleet/map), again and again.

A mission that hears nothing for a few seconds goes on: the collision monitor still keeps the robots
apart then.
"""

from __future__ import annotations

import math
from functools import partial
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Path as NavPath
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from rover_fleet.aisles import LOOK_AHEAD, Aisles, Closures, Traffic, Traveller
from rover_fleet.frames import Shift
from rover_fleet.orders import ROBOTS, spoken_name
from rover_interfaces.msg import MissionStatus, PlaceArray
from rover_maps.core import load_grid

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
PERIOD = 0.25  # s
WHOLE = 0.9  # of the known floor of the saved map: a live map that shows less is not that map yet
MAP_PERIOD = 10.0  # s between two looks for aisles
ON_THE_WAY = (MissionStatus.NAVIGATING, MissionStatus.EXPLORING)


class TrafficNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("traffic", **kwargs)
        self.robots = self.declare_parameter("robots", list(ROBOTS)).value
        self.reach = self.declare_parameter("look_ahead", LOOK_AHEAD).value  # m of the path
        self.traffic = Traffic()
        self.closures = Closures()
        self.shown: dict[str, tuple] = {}  # the closed aisle each planner has been told of
        folder = self.declare_parameter("map", "").value  # of the saved map
        self.exploring = self.declare_parameter("explore", False).value  # there is none yet
        self.aisles: Aisles | None = None
        self.mapped = -MAP_PERIOD
        self.floor = math.inf  # cells the saved map knows
        self.names: set[str] = set()  # of its places
        if folder:
            self.use_saved(folder)
        elif self.exploring:
            self.create_subscription(OccupancyGrid, "/fleet/map", self.on_common_map, LATCHED)
            self.create_subscription(String, "/fleet/saved_map", self.on_saved_map, LATCHED)
            self.create_subscription(String, "/fleet/without_map", self.on_without_map, LATCHED)
        else:
            self.get_logger().error("no saved map: the robots will not be allowed to drive")
        self.with_map: set[str] = set()
        self.with_places: set[str] = set()
        self.without_map: set[str] = set()  # they have failed: nobody waits for them
        self.known: dict[str, set[str]] = {}  # the places each robot knows
        self.shifts = {robot: Shift() for robot in self.robots}
        self.ready = self.create_publisher(Bool, "/fleet/ready", LATCHED)
        self.ready.publish(Bool(data=False))
        self.travellers = {robot: Traveller() for robot in self.robots}
        self.waits: dict[str, str] = {}
        self.orders, self.masks, self.infos = {}, {}, []
        self.say = self.create_publisher(String, "/voice/say", 10)
        self.maps = {}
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
            self.maps[robot] = self.create_subscription(
                OccupancyGrid, f"/{robot}/map", partial(self.on_map, robot), LATCHED
            )
            self.create_subscription(
                PlaceArray, f"/{robot}/places", partial(self.on_places, robot), LATCHED
            )
            for kind, topic, callback, qos in (
                (PoseStamped, "fleet/offset", self.on_offset, LATCHED),
                (PoseStamped, "place_on_map", self.on_place, 10),
                (NavPath, "plan", self.on_plan, 10),
                (MissionStatus, "mission/status", self.on_status, LATCHED),
            ):
                self.create_subscription(kind, f"/{robot}/{topic}", partial(callback, robot), qos)
        self.create_timer(PERIOD, self.tick)

    def use_saved(self, folder: str) -> None:
        saved = load_grid(Path(folder))
        self.find_aisles(saved.cells, saved.resolution, saved.origin)
        self.floor = np.count_nonzero(saved.cells >= 0)
        self.names = set(yaml.safe_load((Path(folder) / "places.yaml").read_text()) or {})

    def on_saved_map(self, msg: String) -> None:
        """The robots have explored the building and loaded what became of their maps."""
        self.exploring = False
        self.traffic = Traffic()
        self.closures = Closures()
        self.use_saved(msg.data)
        for robot in self.robots:
            self.check_places(robot)

    def on_without_map(self, msg: String) -> None:
        self.without_map = set(msg.data.split())
        self.tell_ready()

    def on_common_map(self, msg: OccupancyGrid) -> None:
        now = self.now()
        # A closed aisle is known by its number to a planner, so not while there is one.
        if not self.exploring or self.closures.closed or now - self.mapped < MAP_PERIOD:
            return
        self.mapped = now
        info = msg.info
        cells = np.array(msg.data, np.int8).reshape(info.height, info.width)
        self.find_aisles(
            cells,
            info.resolution,
            (info.origin.position.x, info.origin.position.y),
            partial=True,
        )
        # Numbered anew. Who is in an aisle keeps it, everybody else asks again.
        inside = {
            robot: self.aisles.at(*self.travellers[robot].at)
            for robot in self.traffic.owners.values()
            if self.travellers[robot].at
        }
        self.traffic.owners = {aisle: robot for robot, aisle in inside.items() if aisle}

    def on_offset(self, robot: str, msg: PoseStamped) -> None:
        self.shifts[robot] = Shift.of(msg.pose)

    def on_common(self, robot: str, position) -> tuple[float, float]:
        return self.shifts[robot].apply(position.x, position.y)[:2]

    def on_map(self, robot: str, msg: OccupancyGrid) -> None:
        first = robot == self.robots[0]
        now = self.now()
        if robot in self.with_map:
            # One robot's map is enough to keep up with changes. The aisles are numbered anew each
            # time, so not while one is taken.
            if not first or self.traffic.owners or now - self.mapped < MAP_PERIOD:
                return
        info = msg.info
        cells = np.array(msg.data, np.int8).reshape(info.height, info.width)
        if np.count_nonzero(cells >= 0) < WHOLE * self.floor:
            return
        if robot not in self.with_map:
            self.with_map.add(robot)
            self.tell_ready()
        if first and not self.traffic.owners:
            self.mapped = now
            self.find_aisles(
                cells, info.resolution, (info.origin.position.x, info.origin.position.y)
            )

    def on_places(self, robot: str, msg: PlaceArray) -> None:
        # Loading a map ends with its places.
        self.known[robot] = {place.name for place in msg.places}
        self.check_places(robot)

    def check_places(self, robot: str) -> None:
        # Without a saved map there is nothing to have.
        saved = self.floor < math.inf
        if saved and robot not in self.with_places and self.names <= self.known.get(robot, set()):
            self.with_places.add(robot)
            self.tell_ready()

    def tell_ready(self) -> None:
        there = self.with_map & self.with_places
        if there and there >= set(self.robots) - self.without_map:
            self.get_logger().info(f"on the saved map: {', '.join(sorted(there))}")
            self.ready.publish(Bool(data=True))

    def find_aisles(
        self, cells: np.ndarray, resolution: float, origin: tuple, partial: bool = False
    ) -> None:
        before = self.aisles.count if self.aisles else None
        self.aisles = Aisles(cells, resolution, origin, partial)
        if self.aisles.count != before:
            self.get_logger().info(f"{self.aisles.count} narrow aisles in the map")

    def on_place(self, robot: str, msg: PoseStamped) -> None:
        self.travellers[robot].at = self.on_common(robot, msg.pose.position)

    def on_plan(self, robot: str, msg: NavPath) -> None:
        self.travellers[robot].path = [self.on_common(robot, p.pose.position) for p in msg.poses]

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
