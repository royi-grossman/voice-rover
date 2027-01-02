"""Each robot tells the others where it is, and keeps its distance from where they say they are.

Runs once per robot, in its namespace. At the height of the lidars (0.26 m) another robot is only as
large as the core between the two halves of its body, and the depth camera sees ahead only. So the
place another robot reports goes into this robot's costmaps, as the mask of a KeepoutFilter, which
unlike an obstacle layer leaves no traces, and as points into the collision monitor.

Two robots that meet keep right: each finds extra cost on the left side of an oncoming one.
Without that rule both sometimes dodged to the same side. Close to each other the side stays the
same until they are past, however they turn meanwhile: side by side neither is oncoming.
The cost reaches from the other robot to half way between them, where they will meet. Only beside
the robot it came too late for one that turns left early because its goal is there.

If a robot is to go where another one stands, and that one is on its way elsewhere, the planner
may plan that far. Otherwise two robots sent to each other's places would both find no way.

On a saved map a position means the same to all robots. While they explore together, each on a map
of its own, fleet/offset says how these lie to each other.
"""

from __future__ import annotations

import math
from functools import partial

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from rover_fleet.aisles import SILENT
from rover_fleet.frames import Shift
from rover_interfaces.msg import MissionStatus, PlaceArray

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
RATE = 5.0  # Hz
ON_THE_WAY = (MissionStatus.NAVIGATING, MissionStatus.EXPLORING)
HALF_LENGTH, HALF_WIDTH = 0.285, 0.23  # m, of a robot
BODY = 0.37  # m, half its diagonal
PLANNER_RADIUS = 0.5  # robot_radius in nav2.yaml: what the planner keeps from every obstacle
FADE = 0.6  # m over which the cost falls to nothing, like inflation_radius - robot_radius
CELL = 0.1
# m beside an oncoming robot that are made expensive. With 0.8 a robot whose goal lay to its left went
# round the cost in a wide turn to the left, where the other one went, too.
KEEP_RIGHT = 2.0
ONCOMING = 0.1  # m/s towards me
REACH = 2.5  # m from an oncoming robot towards me, at most, that the expensive side goes on
CLOSE = 2.5  # m between two robots within which the side to pass on no longer changes
FORGET = 20.0  # s after which it does, if the other one no longer comes towards me
POINTS_PER_SIDE = 6


def mask(
    radius: float,
    side: tuple[float, float] = (0.0, 0.0),
    towards: tuple[float, float] = (0.0, 0.0),
) -> np.ndarray:
    """A square of cells round a robot: 100 up to `radius`, then falling to 0.

    `side`, in metres from the robot, is where not to pass it, and `towards`, at a right angle to
    it, how far that goes on. Cost, but no 100, reaches over the rectangle between them.
    """
    half = math.ceil((radius + FADE + math.hypot(*side, *towards)) / CELL)
    axis = (np.arange(-half, half) + 0.5) * CELL
    x, y = np.meshgrid(axis, axis)
    near_x, near_y = np.zeros_like(x), np.zeros_like(y)  # the point of the rectangle next to a cell
    for dx, dy in (side, towards):
        if length := math.hypot(dx, dy):
            along = np.clip((x * dx + y * dy) / length**2, 0.0, 1.0)
            near_x, near_y = near_x + along * dx, near_y + along * dy
    distance = np.hypot(x - near_x, y - near_y)
    cost = np.where(distance < radius + FADE, 90.0 * np.exp(-3.0 * (distance - radius)), 0.0)
    cost = np.where(np.hypot(x, y) <= radius, 100.0, np.minimum(cost, 90.0))
    return cost.round().astype(np.int8)


def half_way(side: tuple[float, float], gap: float, radius: float) -> tuple[float, float]:
    """From an oncoming robot towards me, so far that a mask of `radius` ends half way."""
    length = min(max(gap / 2 - radius, 0.0), REACH) / KEEP_RIGHT
    return -side[1] * length, side[0] * length


class Meeting:
    """With one other robot, from when it comes towards me until we are past each other."""

    def __init__(self) -> None:
        self.ahead: tuple[float, float] | None = None  # the way to it, as the meeting began
        self.since = 0.0  # when it last came towards me

    def wrong_side(self, me, other, velocity, now: float) -> tuple[float, float]:
        """Where not to pass it, in metres from it: to the left of it, as I saw it coming."""
        dx, dy = other[0] - me[0], other[1] - me[1]
        gap = math.hypot(dx, dy)
        if gap < 1e-6:
            return 0.0, 0.0
        oncoming = -(velocity[0] * dx + velocity[1] * dy) / gap >= ONCOMING
        if self.ahead and (
            dx * self.ahead[0] + dy * self.ahead[1] < 0.0  # past
            or (not oncoming and (gap > CLOSE or now - self.since > FORGET))
        ):
            self.ahead = None
        if oncoming:
            self.since = now
            if self.ahead is None or gap > CLOSE:
                self.ahead = dx / gap, dy / gap
        if self.ahead is None:
            return 0.0, 0.0
        return -self.ahead[1] * KEEP_RIGHT, self.ahead[0] * KEEP_RIGHT


def lethal_radius(gap: float, goal_gap: float = math.inf) -> float:
    """For the planner, which looks at the robot's centre only.

    It must not find its own robot inside: then it would find no way out either. The same goes for a
    goal the other robot is about to leave.
    """
    return max(0.0, min(BODY + PLANNER_RADIUS, gap - 2 * CELL, goal_gap - 2 * CELL))


def outline(x: float, y: float, yaw: float) -> np.ndarray:
    """Points round the body of a robot, at a height the collision monitor looks at."""
    side = np.linspace(-1.0, 1.0, POINTS_PER_SIDE)
    one = np.ones_like(side)
    corners = np.vstack([np.c_[side, one], np.c_[side, -one], np.c_[one, side], np.c_[-one, side]])
    points = corners * (HALF_LENGTH, HALF_WIDTH)
    turn = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    points = points @ turn.T + (x, y)
    return np.c_[points, np.full(len(points), 0.15)]


class Neighbours(Node):
    def __init__(self) -> None:
        super().__init__("neighbours")
        others = [name for name in self.declare_parameter("others", [""]).value if name]
        self.others: dict[str, tuple[float, float, float]] = {}  # the last place each reported
        self.velocities: dict[str, tuple[float, float]] = {}
        self.meetings = {name: Meeting() for name in others}
        self.heard: dict[str, float] = {}
        self.leaving: dict[str, float] = {}  # when each last reported to be on its way
        self.places: dict[str, tuple[float, float]] = {}
        self.goal = ""  # the name of the place this robot is going to
        self.shifts = {name: Shift() for name in ("", *others)}  # onto the common map, "": mine
        for name in self.shifts:
            self.create_subscription(
                PoseStamped,
                f"/{name}/fleet/offset" if name else "fleet/offset",
                partial(self.on_offset, name),
                LATCHED,
            )
        self.create_subscription(PlaceArray, "places", self.on_places, LATCHED)
        self.create_subscription(MissionStatus, "mission/status", self.on_status, LATCHED)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.place = self.create_publisher(PoseStamped, "place_on_map", 10)
        self.points = self.create_publisher(PointCloud2, "neighbours/points", 10)
        self.masks, self.infos = {}, []
        for kind in ("planner", "controller"):
            topic = f"neighbours/{kind}_mask"
            self.masks[kind] = self.create_publisher(OccupancyGrid, topic, LATCHED)
            info = self.create_publisher(CostmapFilterInfo, f"neighbours/{kind}_info", LATCHED)
            info.publish(CostmapFilterInfo(type=0, filter_mask_topic=self.resolve_topic_name(topic),
                                           base=0.0, multiplier=1.0))  # fmt: skip
            self.infos.append(info)
        for name in others:
            self.create_subscription(
                PoseStamped, f"/{name}/place_on_map", partial(self.on_other, name), 10
            )
            self.create_subscription(
                MissionStatus,
                f"/{name}/mission/status",
                partial(self.on_other_status, name),
                LATCHED,
            )
        self.create_timer(1.0 / RATE, self.tick)

    def on_offset(self, name: str, msg: PoseStamped) -> None:
        self.shifts[name] = Shift.of(msg.pose)

    def on_my_map(self, name: str, pose) -> tuple[float, float, float]:
        at = Shift.of(pose)
        common = self.shifts[name].apply(at.x, at.y, at.yaw)
        return self.shifts[""].inverse().apply(*common)

    def on_places(self, msg: PlaceArray) -> None:
        self.places = {p.name.lower(): (p.pose.position.x, p.pose.position.y) for p in msg.places}

    def on_status(self, msg: MissionStatus) -> None:
        self.goal = msg.place.lower() if msg.state in ON_THE_WAY else ""

    def on_other_status(self, name: str, msg: MissionStatus) -> None:
        if msg.state in ON_THE_WAY:
            self.leaving[name] = self.now()
        else:
            self.leaving.pop(name, None)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def goal_gap(self, name: str) -> float:
        """From my goal to a robot that is on its way elsewhere; endless if that is not so."""
        goal = self.places.get(self.goal)
        if goal is None or self.now() - self.leaving.get(name, -math.inf) > SILENT:
            return math.inf
        return math.dist(goal, self.others[name][:2])

    def on_other(self, name: str, msg: PoseStamped) -> None:
        # Kept when it falls silent: a robot whose software has died still stands there.
        px, py, yaw = self.on_my_map(name, msg.pose)
        now = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        elapsed = now - self.heard.get(name, now)
        if elapsed > 0.0:
            x, y, _ = self.others[name]
            old = self.velocities.get(name, (0.0, 0.0))
            new = ((px - x) / elapsed, (py - y) / elapsed)
            self.velocities[name] = tuple(0.7 * a + 0.3 * b for a, b in zip(old, new, strict=True))
        self.heard[name] = now
        self.others[name] = (px, py, yaw)

    def tick(self) -> None:
        try:
            at = self.buffer.lookup_transform("map", "base_footprint", Time())
        except TransformException:
            return
        here = PoseStamped(header=at.header)
        t = at.transform
        here.pose.position.x, here.pose.position.y = t.translation.x, t.translation.y
        here.pose.orientation = t.rotation
        self.place.publish(here)
        header = Header(frame_id="map", stamp=self.get_clock().now().to_msg())
        points = [outline(*other) for other in self.others.values()]
        self.points.publish(
            point_cloud2.create_cloud_xyz32(header, np.vstack(points) if points else [])
        )
        # One mask holds one robot: with more, the nearest is the one that matters.
        gaps = {
            name: math.hypot(x - t.translation.x, y - t.translation.y)
            for name, (x, y, _) in self.others.items()
        }
        if gaps:
            name = min(gaps, key=gaps.get)
            me = (t.translation.x, t.translation.y)
            sides = {
                name: self.meetings[name].wrong_side(
                    me, other, self.velocities.get(name, (0.0, 0.0)), self.now()
                )
                for name, other in self.others.items()
            }
            side = sides[name]
            radius = lethal_radius(gaps[name], self.goal_gap(name))
            for kind, r in (("planner", radius), ("controller", BODY)):
                cells = mask(r, side, half_way(side, gaps[name], r))
                self.publish_mask(kind, header, name, cells)

    def publish_mask(self, kind: str, header: Header, name: str, cells: np.ndarray) -> None:
        x, y, _ = self.others[name]
        grid = OccupancyGrid(header=header)
        grid.info.resolution = CELL
        grid.info.height, grid.info.width = cells.shape
        grid.info.origin.position.x = x - cells.shape[1] * CELL / 2
        grid.info.origin.position.y = y - cells.shape[0] * CELL / 2
        grid.info.origin.orientation.w = 1.0
        grid.data = cells.ravel().tolist()
        self.masks[kind].publish(grid)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Neighbours()
    executor = EventsExecutor()  # less than half the cost per message, see DESIGN.md
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
