"""Hands spoken and typed orders to the right robot.

"Robot two, go to area B" goes to that robot, "send a robot to area C" or "go to area C" to the free
robot with the shortest way, measured by each robot's own planner. If all are busy it waits for the
first that is free. "Stop" is for everybody and does not depend on this node: every mission listens
to the stop listener itself. A stop for one robot or all also drops the orders that wait here.

"Explore the building" is for all of them: they share it out among themselves.

Until every robot is on the shared map, orders to drive are kept: before that the rule for narrow
aisles and the places of the robots mean nothing. If there is no map yet, exploring makes it.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from functools import partial

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Empty, String

from rover_fleet.orders import ROBOTS, To, address, nearest, path_length, spoken_name
from rover_interfaces.msg import MissionStatus, Place, PlaceArray, VoiceCommand
from rover_voice.intent import MOTION, SIGN_NAMES, Action, Intent, parse
from rover_voice.stopgate import StopGuard

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
FREE = (
    MissionStatus.IDLE,
    MissionStatus.SUCCEEDED,
    MissionStatus.FAILED,
    MissionStatus.CHARGING,
)
MAKES_THE_MAP = (Action.EXPLORE, Action.RESUME)
PLANNING_TIME = 3.0  # s for all planners to answer
ANSWER_TIME = 10.0  # s in which what is said may answer a robot's question, as in the mission
NO_VERB = 0.75  # below this confidence the parser heard a place, and no verb with it
SETTLING_TIME = 2.0  # s after an order in which a robot counts as busy, whatever its status says
# Without a name these are for everybody; the rest that does not drive needs one.
FOR_ALL = (Action.PAUSE, Action.RESUME, Action.STATUS)


@dataclass
class Job:
    command: VoiceCommand
    distances: dict[str, float] = field(default_factory=dict)
    asked: set[str] = field(default_factory=set)
    timer: object = None


class Dispatcher(Node):
    def __init__(self) -> None:
        super().__init__("dispatcher")
        self.robots = self.declare_parameter("robots", list(ROBOTS)).value
        self.states: dict[str, int] = {}
        self.ordered: dict[str, float] = {}
        self.places: dict[str, PoseStamped] = {}
        self.named: dict[str, Place] = {}
        self.all_places = self.create_publisher(PlaceArray, "/places", LATCHED)
        self.explore = self.declare_parameter("explore", False).value  # there is no map yet
        self.ready = False  # every robot is on the shared map, see traffic.py
        self.early: list[str] = []  # orders to drive given before that
        self.jobs: deque[Job] = deque()
        self.job: Job | None = None  # whose distances are being measured
        self.asked: tuple[str, float] | None = None  # the robot that asked "did you mean", when
        self.guard = StopGuard()
        self.say = self.create_publisher(String, "/voice/say", 10)
        self.everybody = self.create_publisher(VoiceCommand, "/voice/command", 10)
        self.commands, self.planners, self.others = {}, {}, {}
        for robot in self.robots:
            self.commands[robot] = self.create_publisher(
                VoiceCommand, f"/{robot}/voice/command", 10
            )
            self.others[robot] = self.create_publisher(Empty, f"/{robot}/voice/other_order", 10)
            self.planners[robot] = ActionClient(
                self, ComputePathToPose, f"/{robot}/compute_path_to_pose"
            )
            self.create_subscription(
                MissionStatus, f"/{robot}/mission/status", partial(self.on_status, robot), LATCHED
            )
            self.create_subscription(
                String, f"/{robot}/voice/say", partial(self.on_robot_says, robot), 10
            )
            self.create_subscription(PlaceArray, f"/{robot}/places", self.on_places, LATCHED)
        self.create_subscription(String, "/voice/transcript", partial(self.on_text, True), 10)
        self.create_subscription(String, "/voice/text_in", partial(self.on_text, False), 10)
        self.create_subscription(VoiceCommand, "/voice/command", self.on_everybody, 10)
        self.create_subscription(Bool, "/fleet/ready", self.on_ready, LATCHED)
        self.without_map: set[str] = set()  # not sent anywhere, unless by name
        self.create_subscription(
            String,
            "/fleet/without_map",
            lambda msg: setattr(self, "without_map", set(msg.data.split())),
            LATCHED,
        )
        self.create_timer(0.5, self.next_job)

    # -- what the robots report -----------------------------------------------------------------

    def on_status(self, robot: str, msg: MissionStatus) -> None:
        self.states[robot] = msg.state

    def on_robot_says(self, robot: str, msg: String) -> None:
        if msg.data.startswith("Did you mean"):
            self.asked = robot, self.now()
        self.say.publish(String(data=f"{spoken_name(robot).capitalize()}: {msg.data}"))

    def on_places(self, msg: PlaceArray) -> None:
        for place in msg.places:
            if place.name != "home":  # each robot has its own
                pose = PoseStamped(header=msg.header, pose=place.pose)
                pose.header.frame_id = "map"
                self.places[place.name.lower()] = pose
                self.named[place.name.lower()] = place
        # The names the speech recogniser listens out for.
        self.all_places.publish(PlaceArray(header=msg.header, places=list(self.named.values())))

    # -- orders ---------------------------------------------------------------------------------

    def on_everybody(self, msg: VoiceCommand) -> None:
        if msg.action == VoiceCommand.STOP:
            self.guard.stop()
            self.forget_jobs()

    def on_ready(self, msg: Bool) -> None:
        self.ready = msg.data
        if self.ready:
            self.explore = False
            early, self.early = self.early, []
            for text in early:
                self.on_text(False, String(data=text))

    def on_text(self, spoken: bool, msg: String) -> None:
        text = msg.data.strip()
        if not text:
            return
        who, order = address(text)
        intent = parse(order, tuple(self.places), vocabulary=SIGN_NAMES)
        missing = who if isinstance(who, str) and who not in self.robots else None
        if missing and intent.action is Action.STOP:
            who, missing = To.EVERYBODY, None  # a wrong number must not keep a robot going
        if spoken and self.guard.blocks(intent.action):
            return
        command = self.command(text, intent)
        action = intent.action
        self.get_logger().info(
            f"'{text}' -> {getattr(who, 'value', who)}, {action.name} {intent.place}"
        )
        if missing:
            self.say.publish(String(data=f"There is no {spoken_name(missing)}."))
            return
        asked, self.asked = self.asked, None
        if asked and self.now() - asked[1] <= ANSWER_TIME and who is To.ANYBODY:
            if action is Action.GO_TO and intent.confidence < NO_VERB:
                who = asked[0]  # maybe a "no" heard as "north corner": it asks again
        # A robot that has asked "did you mean" must not take a later "yes" as meant for it.
        if who is not To.EVERYBODY:
            hears = self.robots[0] if who is To.ANYBODY and action is Action.UNKNOWN else who
            for robot in self.robots:
                if robot != hears:
                    self.others[robot].publish(Empty())
        if action is Action.UNKNOWN and not self.ready:
            # The robot would ask what was meant, and drive after a "yes".
            text = "The robots are still finding themselves on the map. Say it again in a moment."
            if self.explore:
                text = "I did not understand that. Tell the robots to explore the building first."
            self.say.publish(String(data=text))
            return
        if action in MOTION and not self.ready and not (self.explore and action in MAKES_THE_MAP):
            if self.explore and MissionStatus.EXPLORING not in self.states.values():
                text = "The robots do not know the building yet. Tell them to explore it first."
                self.say.publish(String(data=text))
                return
            if self.explore and not self.early:
                text = "The robots are still exploring. Then they will go."
                self.say.publish(String(data=text))
            elif not self.early:
                text = "The robots are still finding themselves on the map. Then they will go."
                self.say.publish(String(data=text))
            self.early.append(msg.data)
            return
        if action is Action.STOP:
            self.forget_jobs()
        if action is Action.STOP and who in (To.ANYBODY, To.EVERYBODY):
            self.everybody.publish(command)
        elif who is To.EVERYBODY or (
            who is To.ANYBODY and (action in FOR_ALL or action is Action.EXPLORE)
        ):
            for robot in self.robots:
                self.order(robot, command)
        elif who is not To.ANYBODY:
            self.order(who, command)
        elif action is Action.UNKNOWN:
            self.order(self.robots[0], command)  # it knows how to ask back
        elif action in MOTION and action is not Action.RETURN_HOME:
            self.jobs.append(Job(command))
            self.next_job()
        else:
            self.say.publish(String(data="Which robot do you mean?"))

    def forget_jobs(self) -> None:
        """After a stop, whoever it was for, no robot sets off without a new order: the one that has
        just been stopped is free, and would be given the next job in the queue."""
        if self.jobs or self.job or self.early:
            self.say.publish(String(data="I've dropped the orders that were waiting."))
        self.jobs.clear()
        self.early.clear()
        self.drop_job()

    def command(self, text: str, intent: Intent) -> VoiceCommand:
        command = VoiceCommand(
            transcript=text,
            action=int(intent.action),
            place=intent.place,
            item=intent.item,
            confidence=float(intent.confidence),
            stops=list(intent.stops),
        )
        command.header.stamp = self.get_clock().now().to_msg()
        return command

    def order(self, robot: str, command: VoiceCommand) -> None:
        self.ordered[robot] = self.now()
        self.commands[robot].publish(command)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # -- who is nearest -------------------------------------------------------------------------

    def free(self) -> list[str]:
        settled = self.now() - SETTLING_TIME
        return [
            robot
            for robot in self.robots
            if self.states.get(robot) in FREE
            and robot not in self.without_map
            and self.ordered.get(robot, -math.inf) < settled
        ]

    def next_job(self) -> None:
        if self.job or not self.jobs:
            return
        free = self.free()
        if not free:
            job = self.jobs[0]
            if not job.asked:
                job.asked.add("waiting")
                self.say.publish(String(data="Both robots are busy. The first one free will go."))
            return
        self.job = job = self.jobs.popleft()
        job.asked = set(free)
        goal = self.places.get(job.command.place.lower())
        if goal is None or len(free) == 1:  # nothing to compare
            job.distances = dict.fromkeys(free, 0.0)
            self.give_away(job)
            return
        for robot in free:
            planner = self.planners[robot]
            if not planner.server_is_ready():
                job.distances[robot] = math.inf
                continue
            request = ComputePathToPose.Goal(goal=goal, use_start=False, planner_id="Grid")
            planner.send_goal_async(request).add_done_callback(partial(self.accepted, job, robot))
        job.timer = self.create_timer(PLANNING_TIME, partial(self.give_away, job))
        self.measured(job)

    def accepted(self, job: Job, robot: str, future) -> None:
        handle = future.result()
        if not handle.accepted:
            job.distances[robot] = math.inf
            self.measured(job)
            return
        handle.get_result_async().add_done_callback(partial(self.planned, job, robot))

    def planned(self, job: Job, robot: str, future) -> None:
        poses = future.result().result.path.poses
        points = [(p.pose.position.x, p.pose.position.y) for p in poses]
        job.distances[robot] = path_length(points) if points else math.inf
        self.measured(job)

    def measured(self, job: Job) -> None:
        if job is self.job and job.asked <= job.distances.keys():
            self.give_away(job)

    def give_away(self, job: Job) -> None:
        if job is not self.job:
            return
        self.drop_job()
        # No planner found a way: the mission tries again and says why, so somebody gets it.
        robot = nearest(job.distances) or min(job.asked)
        ways = ", ".join(f"{name} {d:.1f} m" for name, d in sorted(job.distances.items()))
        self.get_logger().info(f"'{job.command.transcript}' goes to {robot} ({ways})")
        self.order(robot, job.command)

    def drop_job(self) -> None:
        if self.job and self.job.timer:
            self.destroy_timer(self.job.timer)
        self.job = None


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Dispatcher()
    executor = EventsExecutor()  # less than half the cost per message, see DESIGN.md
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
