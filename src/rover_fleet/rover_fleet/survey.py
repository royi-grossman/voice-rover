"""Ends an exploration by several robots: one saved map, and all of them go on with it.

Each robot has explored with a SLAM of its own. When the first one says the building is explored and
nobody is at it any more, their pose graphs are put into one (join_graphs in rover_fleet_map) and
saved like any map of rover_maps. Then every robot loads it, near where it knows it stands.
/fleet/saved_map names the folder after that.
"""

from __future__ import annotations

import os
import subprocess
import threading
import time
from functools import partial
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from slam_toolbox.srv import SerializePoseGraph
from std_msgs.msg import String

from rover_fleet.frames import Shift
from rover_fleet.orders import ROBOTS
from rover_interfaces.msg import MissionStatus, PlaceArray

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
SILENT = 10.0  # s without news from a mission, which reports twice a second while it is at work
EXPLORED = "explored"  # what a mission says of itself when the whole building is


class Problem(Exception):
    """Said to the user in one line."""


class Progress:
    """Who has explored, and who is still at it."""

    def __init__(self, robots: list[str]):
        self.exploring = dict.fromkeys(robots, False)
        self.heard = dict.fromkeys(robots, 0.0)
        self.explored = False

    def status(self, robot: str, now: float, msg: MissionStatus) -> None:
        self.heard[robot] = now
        if msg.state == MissionStatus.EXPLORING:
            self.exploring[robot] = True
        elif msg.state != MissionStatus.PAUSED:  # somebody who pauses goes on later
            self.explored |= self.exploring[robot] and msg.detail == EXPLORED
            self.exploring[robot] = False

    def done(self, now: float) -> bool:
        """A robot that is done has seen everything the others reported too. One that has died in
        the middle of it holds up nobody."""
        busy = any(at_it and now - self.heard[r] <= SILENT for r, at_it in self.exploring.items())
        return self.explored and not busy


def plan(folder: Path, robots: list[str], shifts: dict, places: dict) -> dict:
    """What join_graphs needs to know."""
    return {
        "robots": [
            {
                "graph": str(folder / robot),
                "shift": [shifts[robot].x, shifts[robot].y, shifts[robot].yaw],
                "places": places.get(robot, {}),
            }
            for robot in robots
        ]
    }


class Survey(Node):
    def __init__(self) -> None:
        super().__init__("survey")
        self.robots = self.declare_parameter("robots", list(ROBOTS)).value
        self.folder = Path(self.declare_parameter("folder", "out/maps/fleet").value).resolve()
        self.progress = Progress(self.robots)
        self.shifts = {robot: Shift() for robot in self.robots}
        self.places: dict[str, dict] = {}
        self.stands: dict[str, tuple] = {}
        self.saved = self.create_publisher(String, "/fleet/saved_map", LATCHED)
        self.say = self.create_publisher(String, "/voice/say", 10)
        self.savers = {}
        for robot in self.robots:
            self.savers[robot] = self.create_client(
                SerializePoseGraph, f"/{robot}/slam_toolbox/serialize_map"
            )
            for kind, topic, callback, qos in (
                (MissionStatus, "mission/status", self.on_status, LATCHED),
                (PoseStamped, "fleet/offset", self.on_offset, LATCHED),
                (PoseStamped, "place_on_map", self.on_stand, 10),
                (PlaceArray, "places", self.on_places, LATCHED),
            ):
                self.create_subscription(kind, f"/{robot}/{topic}", partial(callback, robot), qos)
        self.work: threading.Thread | None = None
        self.create_timer(1.0, self.look)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_status(self, robot: str, msg: MissionStatus) -> None:
        self.progress.status(robot, self.now(), msg)

    def on_offset(self, robot: str, msg: PoseStamped) -> None:
        self.shifts[robot] = Shift.of(msg.pose)

    def on_stand(self, robot: str, msg: PoseStamped) -> None:
        shift = Shift.of(msg.pose)
        self.stands[robot] = (shift.x, shift.y, shift.yaw)

    def on_places(self, robot: str, msg: PlaceArray) -> None:
        self.places[robot] = {}
        for place in msg.places:
            if place.name != "home":  # each robot has its own
                at = Shift.of(place.pose)
                self.places[robot][place.name] = [at.x, at.y, at.yaw, int(place.observations)]

    def look(self) -> None:
        if self.work is None and self.progress.done(self.now()):
            self.work = threading.Thread(target=self.finish, daemon=True)
            self.work.start()

    def finish(self) -> None:
        self.tell("The building is explored. I'm putting the maps together.")
        try:
            self.join()
            self.load()
        except (Problem, subprocess.SubprocessError, OSError) as problem:
            self.get_logger().error(str(problem))
            self.tell("I could not put the maps of the robots together.")
            return
        self.saved.publish(String(data=str(self.folder)))
        self.tell("Every robot has the map of the building now.")

    def tell(self, text: str) -> None:
        self.get_logger().info(text)
        self.say.publish(String(data=text))

    def join(self) -> None:
        parts = self.folder / "parts"
        parts.mkdir(parents=True, exist_ok=True)
        with_graph = []
        for robot in self.robots:
            request = SerializePoseGraph.Request(filename=str(parts / robot))
            future = self.savers[robot].call_async(request)
            end = time.monotonic() + 120.0
            while not future.done() and time.monotonic() < end:
                time.sleep(0.1)
            if future.done() and future.result().result == 0:
                with_graph.append(robot)
            else:
                self.get_logger().error(f"{robot} has no map to give")
        if not with_graph:
            raise Problem("no robot could save its map")
        description = plan(parts, with_graph, self.shifts, self.places)
        (self.folder / "join.yaml").write_text(yaml.safe_dump(description))
        tool = Path(get_package_prefix("rover_fleet_map")) / "lib/rover_fleet_map/join_graphs"
        self.run([str(tool), str(self.folder)])

    def load(self) -> None:
        tool = Path(get_package_prefix("rover_maps")) / "lib/rover_maps/maps"
        for robot in self.robots:
            if robot not in self.stands:
                raise Problem(f"{robot} does not say where it is")
            near = self.shifts[robot].apply(*self.stands[robot])
            self.run(
                [str(tool), "--folder", str(self.folder.parent), "load", self.folder.name,
                 "--near", *[f"{v:.3f}" for v in near], "--ros-args", "-r", f"__ns:=/{robot}",
                 *[arg for t in ("/tf", "/tf_static") for arg in ("-r", f"{t}:=/{robot}{t}")]]
            )  # fmt: skip

    def run(self, command: list[str]) -> None:
        done = subprocess.run(
            command, capture_output=True, text=True, timeout=900, env=os.environ, check=False
        )
        for line in (done.stdout + done.stderr).splitlines():
            self.get_logger().info(line)
        if done.returncode:
            raise Problem(f"{Path(command[0]).name} failed ({done.returncode})")


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Survey()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
