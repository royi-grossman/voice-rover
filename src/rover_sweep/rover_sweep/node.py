"""Sweeps the area of a place on "sweep area B".

Listens for VoiceCommand SWEEP, drives the lanes of core.py with Nav2 and says what share of the
free floor the robot's middle passed within half its width of, as the map and TF have it. Any
command that moves or stops the robot, or the mission setting off by itself, ends the sweep.
/sweep/covered (std_msgs/Float32, per cent) follows the progress.
"""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformException, TransformListener

from rover_interfaces.msg import MissionStatus, PlaceArray, VoiceCommand
from rover_sweep import core

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
KEEP = (
    VoiceCommand.UNKNOWN,
    VoiceCommand.STATUS,
    VoiceCommand.LIST_PLACES,
    VoiceCommand.WHERE,
    VoiceCommand.SCHEDULE,
    VoiceCommand.REMEMBER,
)
# As in rover_mission: Nav2 can lose a goal that comes in just when the last one ends.
SILENT = 5.0  # s without a report since the goal was accepted
SENT_AGAIN = 2  # times, at most


class SweepNode(Node):
    def __init__(self):
        super().__init__("sweep")
        self.grid: core.Grid | None = None
        self.places: dict = {}
        self.area: core.Area | None = None
        self.name = ""
        self.goals: list = []
        self.path: list = []
        self.number = 0  # of the goal whose answers still count
        self.goal_handle = None
        # Its number, when it was accepted and how often it was sent again; None once Nav2 reports.
        self.waiting: tuple[int, float, int] | None = None
        self.sent: tuple | None = None  # that goal
        self.begin_at = 0.0
        self.total = 0
        self.failed = 0
        self.busy = False  # the mission drives
        self.blind = False  # a sensor the robot cannot drive without is silent (rover_sensorwatch)

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        # To a lane with the planner, along it with the controller alone: it must stay straight.
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.follow = ActionClient(self, FollowPath, "follow_path")
        self.create_subscription(OccupancyGrid, "map", self.on_map, LATCHED)
        self.create_subscription(PlaceArray, "places", self.on_places, LATCHED)
        self.create_subscription(VoiceCommand, "voice/command", self.on_command, 10)
        self.create_subscription(MissionStatus, "mission/status", self.on_mission, 10)
        self.create_subscription(Bool, "sensors/blind", self.on_blind, LATCHED)
        # And the localisation watch (rover_relocalise): lost, no lane means anything.
        self.lost = False
        self.create_subscription(Bool, "localisation/lost", self.on_lost, LATCHED)
        self.voice = self.create_publisher(String, "voice/say", 10)
        self.covered = self.create_publisher(Float32, "sweep/covered", LATCHED)
        self.create_timer(0.2, self.tick)

    def on_map(self, msg: OccupancyGrid):
        cells = np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width)
        origin = (msg.info.origin.position.x, msg.info.origin.position.y)
        self.grid = core.Grid(cells, msg.info.resolution, origin)

    def on_places(self, msg: PlaceArray):
        self.places = {p.name.lower(): (p.name, p.pose) for p in msg.places}

    def on_mission(self, msg: MissionStatus):
        self.busy = msg.state not in (
            MissionStatus.IDLE,
            MissionStatus.SUCCEEDED,
            MissionStatus.FAILED,
            MissionStatus.PAUSED,
        )
        if self.area and self.busy and self.now() > self.begin_at:
            self.end("The sweep is off.")

    def on_blind(self, msg: Bool):
        self.blind = msg.data
        if self.blind and self.area:
            self.end("The sweep is off.")

    def on_lost(self, msg: Bool):
        self.lost = msg.data
        if self.lost and self.area:
            self.end("The sweep is off.")

    def on_command(self, msg: VoiceCommand):
        if msg.action == VoiceCommand.SWEEP:
            self.start(msg.place)
        elif self.area and msg.action not in KEEP:
            self.end("" if msg.action == VoiceCommand.STOP else "The sweep is off.")

    def say(self, text: str):
        self.get_logger().info(f"say: {text}")
        self.voice.publish(String(data=text))

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def start(self, place: str):
        if self.area:
            self.end("")
        if self.blind or self.lost:
            return  # the mission says why
        found = self.places.get(place.lower())
        if not found or self.grid is None:
            self.say(f"I don't know where {place} is yet. Ask me to explore first.")
            return
        name, pose = found
        yaw = 2.0 * math.atan2(pose.orientation.z, pose.orientation.w)
        yaw = core.squared(yaw, core.wall_direction(self.grid))
        area = core.area_of(pose.position.x, pose.position.y, yaw)
        pieces = core.lanes(self.grid, area)
        if not pieces:
            self.say(f"I see no free floor to sweep at {name}.")
            return
        self.area, self.name, self.path, self.failed = area, name, [], 0
        self.goals = []
        for a, b in pieces:
            self.goals += [(False, a, b), (True, a, b)]  # get there, then drive it
        self.total = len(self.goals)
        # A moment for the mission to drop what it was doing: its cancel must not hit our goal.
        self.begin_at = self.now() + 1.5
        self.covered.publish(Float32(data=0.0))
        self.say(f"Sweeping {name}.")

    def end(self, why: str):
        self.area, self.goals = None, []
        self.number += 1
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        if why:
            self.say(why)

    def pose_at(self, point, heading: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x, pose.pose.position.y = point
        pose.pose.orientation.z = math.sin(heading / 2)
        pose.pose.orientation.w = math.cos(heading / 2)
        return pose

    def straight(self, start, end, heading: float) -> Path:
        path = Path()
        path.header.frame_id = "map"
        count = max(2, int(math.dist(start, end) / 0.05) + 1)
        path.poses = [
            self.pose_at(
                (start[0] + f * (end[0] - start[0]), start[1] + f * (end[1] - start[1])), heading
            )  # fmt: skip
            for f in np.linspace(0.0, 1.0, count)
        ]
        return path

    def tick(self):
        if not self.area or self.now() < self.begin_at:
            return
        try:
            t = self.buffer.lookup_transform("map", "base_footprint", Time()).transform
        except TransformException:
            return
        here = (t.translation.x, t.translation.y)
        # The way to the first lane does not count.
        if len(self.goals) < self.total - 1 and (
            not self.path or math.dist(self.path[-1], here) > 0.05
        ):
            self.path.append(here)
            done = 100.0 * core.share(self.grid, self.area, self.path)
            self.covered.publish(Float32(data=done))
        self.look_for_lost_goal()
        if self.goal_handle is None and self.number % 2 == 0:
            self.next_goal()

    def next_goal(self, again: int = 0):
        if not self.goals:
            done = round(100.0 * core.share(self.grid, self.area, self.path))
            left = f" {self.failed} drives did not get through." if self.failed else ""
            self.say(f"I have swept {self.name}: {done} percent of the free floor.{left}")
            self.end("")
            return
        if not (self.nav.server_is_ready() and self.follow.server_is_ready()):
            return
        lane, start, end = self.goals.pop(0)
        heading = math.atan2(end[1] - start[1], end[0] - start[0])
        if lane:
            client, goal = self.follow, FollowPath.Goal(path=self.straight(start, end, heading))
        else:
            client, goal = self.nav, NavigateToPose.Goal(pose=self.pose_at(start, heading))
        self.number += 1  # odd: a goal is on its way
        number = self.number

        def over():
            if number == self.number:
                self.waiting = None
                self.goal_handle = None
                self.number += 1

        def answered(future):
            handle = future.result()
            if number != self.number:
                if handle.accepted:
                    handle.cancel_goal_async()
            elif not handle.accepted:
                self.failed += 1
                over()
            else:
                self.goal_handle = handle
                if self.waiting:
                    self.waiting = (number, self.now(), again)
                    self.sent = (lane, start, end)
                handle.get_result_async().add_done_callback(finished)

        def finished(future):
            if number == self.number and future.result().status != 4:  # not succeeded
                self.failed += 1
            over()

        def begun(_):
            if number == self.number:
                self.waiting = None

        self.waiting = (number, math.inf, again)
        client.send_goal_async(goal, feedback_callback=begun).add_done_callback(answered)

    def look_for_lost_goal(self):
        number, accepted, again = self.waiting or (None, math.inf, 0)
        if number != self.number or self.now() - accepted < SILENT:
            return
        # Its end is not waited for: Nav2 ends a lost goal only when the next one comes.
        self.goal_handle.cancel_goal_async()
        self.goal_handle, self.waiting = None, None
        self.number += 1
        if again < SENT_AGAIN:
            self.get_logger().warning("Nav2 accepted a goal but never began, sending it again")
            self.goals.insert(0, self.sent)
            self.next_goal(again + 1)
        else:
            self.get_logger().error("Nav2 accepts goals but never begins")
            self.failed += 1


def main(args=None):
    rclpy.init(args=args)
    node = SweepNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
