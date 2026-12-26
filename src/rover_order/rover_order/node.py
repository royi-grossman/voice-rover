"""Puts the stops of "visit A, C and B in the best order" into the shortest order.

The intent parser marks such a trip with item "best"; the mission leaves it alone. This node asks
Nav2's planner for the path lengths, one after the other, and sends the trip again in the chosen
order. It plans only while the robot is not driving: the planner server would drop the navigation's
own request for ours.
"""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from rover_interfaces.msg import MissionStatus, PersonArray, PlaceArray, VoiceCommand
from rover_order import core

LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)
BEST = "best"
FREE = (MissionStatus.IDLE, MissionStatus.SUCCEEDED, MissionStatus.FAILED)


def path_length(path) -> float:
    points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
    return sum(math.dist(a, b) for a, b in zip(points, points[1:], strict=False))


class Order(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("order", **kwargs)
        self._places: dict[str, object] = {}
        self._robot = None
        self._state = MissionStatus.IDLE
        self._job: dict | None = None
        self._planner = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self._commands = self.create_publisher(VoiceCommand, "voice/command", 10)
        self._say = self.create_publisher(String, "voice/say", 10)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10)
        self.create_subscription(PlaceArray, "places", self._on_places, LATCHED)
        self.create_subscription(PersonArray, "people/tracks", self._on_people, 10)
        self.create_subscription(MissionStatus, "mission/status", self._on_status, LATCHED)

    def _on_places(self, msg: PlaceArray) -> None:
        self._places = {p.name: p.pose for p in msg.places}

    def _on_people(self, msg: PersonArray) -> None:
        self._robot = msg.robot

    def _on_status(self, msg: MissionStatus) -> None:
        self._state = msg.state

    def _on_command(self, msg: VoiceCommand) -> None:
        if msg.action == VoiceCommand.GO_TO and msg.item == BEST:
            self._start(msg)
        elif msg.action != VoiceCommand.UNKNOWN:
            self._job = None  # "stop", or another order: the person has the last word

    def _start(self, msg: VoiceCommand) -> None:
        if msg.confidence < 0.6:
            return  # the mission asks again
        stops = list(dict.fromkeys(msg.stops))
        if self._state not in FREE:
            self._speak("Say stop first, then I'll work out the best order.")
            return
        unknown = [s for s in stops if s not in self._places]
        if unknown or len(stops) > core.MOST or self._robot is None:
            self._send(msg, stops)  # nothing to work out: as spoken
            return
        self._job = {"command": msg, "stops": stops, "todo": core.pairs(stops), "lengths": {}}
        self._next(self._job)

    def _pose(self, name: str) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose = self._robot if name == core.HERE else self._places[name]
        return pose

    def _next(self, job: dict) -> None:
        if job is not self._job:
            return
        if not job["todo"]:
            self._job = None
            chosen = core.best(job["stops"], job["lengths"])
            self._speak(core.announcement(job["stops"], chosen, job["lengths"]))
            self._send(job["command"], chosen)
            return
        start, end = job["todo"].pop(0)
        # The planner server has two planners, so one has to be named. The grid one finds a way
        # also to a place close to something.
        goal = ComputePathToPose.Goal(
            start=self._pose(start), goal=self._pose(end), use_start=True, planner_id="Grid"
        )
        if not self._planner.server_is_ready():
            self._give_up(job, "my planner does not answer")
            return
        sent = self._planner.send_goal_async(goal)
        sent.add_done_callback(lambda f, pair=(start, end): self._accepted(job, pair, f))

    def _accepted(self, job: dict, pair: tuple, future) -> None:
        handle = future.result()
        if not handle.accepted:
            self._give_up(job, "my planner refused")
            return
        handle.get_result_async().add_done_callback(lambda f: self._planned(job, pair, f))

    def _planned(self, job: dict, pair: tuple, future) -> None:
        path = future.result().result.path
        if not path.poses:
            self._give_up(job, f"I see no way to {pair[1]}")
            return
        job["lengths"][pair] = path_length(path)
        self._next(job)

    def _give_up(self, job: dict, why: str) -> None:
        if job is not self._job:
            return
        self._job = None
        self._speak(f"I can't work out the best order: {why}. I'll take them as you said them.")
        self._send(job["command"], job["stops"])

    def _send(self, command: VoiceCommand, stops: list[str]) -> None:
        again = VoiceCommand(
            header=command.header,
            transcript=command.transcript,
            action=VoiceCommand.GO_TO,
            place=stops[0],
            confidence=command.confidence,
            stops=stops if len(stops) > 1 else [],
        )
        self._commands.publish(again)

    def _speak(self, text: str) -> None:
        self.get_logger().info(text)
        self._say.publish(String(data=text))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Order()
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
