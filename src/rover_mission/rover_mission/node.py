"""Connects the mission state machine to Nav2, the explorer, the place registry and speech."""

from __future__ import annotations

import math
from collections.abc import Callable
from functools import partial
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from rover_interfaces.action import Explore
from rover_interfaces.msg import MissionStatus, PersonArray, PlaceArray, VoiceCommand
from rover_interfaces.srv import SavePlace
from rover_mission import following, mission

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
CANCEL_TIMEOUT = 3.0  # s
TURN_TIMEOUT = 30  # s for one full turn
OUTCOMES = {
    GoalStatus.STATUS_SUCCEEDED: mission.Outcome.SUCCEEDED,
    GoalStatus.STATUS_CANCELED: mission.Outcome.CANCELED,
}


class MissionNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("mission", **kwargs)
        self._mission = mission.Mission(
            threshold=self.declare_parameter("confidence_threshold", 0.6).value,
            retries=self.declare_parameter("retries", 1).value,
            replan_distance=self.declare_parameter("replan_distance", 0.3).value,
            signs=[s for s in self.declare_parameter("sign_names", [""]).value if s],
        )
        self._retry_delay = self.declare_parameter("retry_delay", 2.0).value
        self._map_frame = self.declare_parameter("map_frame", "map").value
        period = 1.0 / self.declare_parameter("status_rate", 2.0).value

        self._navigate = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._explore = ActionClient(self, Explore, "explore")
        self._spin = ActionClient(self, Spin, "spin")
        self._save = self.create_client(SavePlace, "places/save")
        self._cancel_all = [
            self.create_client(CancelGoal, f"{action}/_action/cancel_goal")
            for action in ("navigate_to_pose", "explore", "spin")
        ]
        self._say = self.create_publisher(String, "voice/say", 10)
        self._status = self.create_publisher(MissionStatus, "mission/status", LATCHED)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10)
        self.create_subscription(PlaceArray, "places", self._on_places, LATCHED)
        # Nav2's tree for a moving goal listens to goal_update.
        self._moved_goal = self.create_publisher(PoseStamped, "goal_update", 10)
        self._follow_tree = str(
            Path(get_package_share_directory("rover_navigation")) / "behavior_trees/follow.xml"
        )
        self.create_subscription(PersonArray, "people/tracks", self._on_people, 10)
        self.create_timer(period, self._heartbeat)

        self._token: int | None = None  # of the goal that may still be running
        self._handles: list = []
        # Goals sent whose end has not been reported (serial -> cancel requested), and the goal
        # waiting for the cancelled ones. Nav2 drops a new goal that arrives while the previous one
        # is still being cancelled; a goal that merely replaces a running one is sent at once.
        self._goals: dict[int, bool] = {}
        self._serial = 0
        self._waiting: Callable[[], None] | None = None
        self._cancel_timer = None
        self._published: tuple | None = None
        self._publish_status()

    # -- inputs ---------------------------------------------------------------------------------

    def _on_command(self, msg: VoiceCommand) -> None:
        self._run(self._mission.on_command(msg.action, msg.place, msg.confidence))

    def _on_people(self, msg: PersonArray) -> None:
        people = [
            following.Person(
                p.id,
                p.pose.pose.position.x,
                p.pose.pose.position.y,
                p.twist.twist.linear.x,
                p.twist.twist.linear.y,
                p.unseen,
            )
            for p in msg.people
        ]
        at, q = msg.robot.position, msg.robot.orientation
        robot = following.Robot(at.x, at.y, 2.0 * math.atan2(q.z, q.w))
        self._run(self._mission.on_people(people, robot, self._now()))

    def _on_places(self, msg: PlaceArray) -> None:
        self._run(
            self._mission.on_places(
                [
                    mission.Place(
                        place.name,
                        place.pose.position.x,
                        place.pose.position.y,
                        2.0 * math.atan2(place.pose.orientation.z, place.pose.orientation.w),
                        place.source,
                    )
                    for place in msg.places
                ]
            )
        )

    # -- effects --------------------------------------------------------------------------------

    def _run(self, effects: list[mission.Effect]) -> None:
        for effect in effects:
            match effect:
                case mission.Say(text):
                    self.get_logger().info(f"say: {text}")
                    self._say.publish(String(data=text))
                case mission.Cancel(everything):
                    self._cancel(everything)
                case mission.Navigate(token, place):
                    self._send_navigate(token, place)
                case mission.Explore(token, until_place):
                    self._send(
                        self._explore,
                        Explore.Goal(until_place=until_place),
                        token,
                        self._explore_done,
                    )
                case following.Chase(token, x, y, yaw):
                    goal = NavigateToPose.Goal(
                        pose=self._pose(x, y, yaw), behavior_tree=self._follow_tree
                    )
                    self._send(self._navigate, goal, token, self._follow_done)
                    self._moved_goal.publish(goal.pose)  # supersedes the end of the last chase
                case following.MoveGoal(x, y, yaw):
                    self._moved_goal.publish(self._pose(x, y, yaw))
                case following.DriveTo(token, x, y, yaw):
                    goal = NavigateToPose.Goal(pose=self._pose(x, y, yaw))
                    self._send(self._navigate, goal, token, self._follow_done)
                case following.Turn(token, angle):
                    goal = Spin.Goal(target_yaw=float(angle))
                    goal.time_allowance.sec = TURN_TIMEOUT
                    self._send(self._spin, goal, token, self._follow_done)
                case mission.SaveHere(name):
                    self._save_here(name)
        self._publish_status()

    def _send_navigate(self, token: int, place: mission.Place) -> None:
        goal = NavigateToPose.Goal(pose=self._pose(place.x, place.y, place.yaw))
        self._send(self._navigate, goal, token, self._navigate_done)

    def _pose(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = self._map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def _send(self, client: ActionClient, goal, token: int, done: Callable) -> None:
        self._token = token
        if any(self._goals.values()):
            self._waiting = partial(self._send, client, goal, token, done)
            if self._cancel_timer is None:
                self._cancel_timer = self.create_timer(CANCEL_TIMEOUT, self._give_up_waiting)
            return
        if not client.server_is_ready():
            self._later(done, token, None)
            return
        feedback = partial(self._on_feedback, token) if done == self._navigate_done else None
        self._serial += 1
        self._goals[self._serial] = False
        future = client.send_goal_async(goal, feedback_callback=feedback)
        future.add_done_callback(partial(self._on_accepted, self._serial, token, done))

    def _on_accepted(self, serial: int, token: int, done: Callable, future) -> None:
        handle = future.result()
        if not handle.accepted:
            self._goal_ended(serial)
        if token != self._token:
            # Stopped or replaced while the goal was on its way. Take it back after a stop; a
            # replaced goal is ended by the one that replaced it.
            if handle.accepted:
                if self._goals.get(serial):
                    handle.cancel_goal_async()
                handle.get_result_async().add_done_callback(lambda _: self._goal_ended(serial))
            return
        if not handle.accepted:
            self._later(done, token, None)
            return
        self._handles.append(handle)
        handle.get_result_async().add_done_callback(
            lambda result: self._on_result(handle, serial, token, done, result)
        )

    def _on_result(self, handle, serial: int, token: int, done: Callable, future) -> None:
        if handle in self._handles:
            self._handles.remove(handle)
        response = future.result()
        self._goal_ended(serial)
        if OUTCOMES.get(response.status) is None:
            self._later(done, token, response)
        else:
            done(token, response)

    def _goal_ended(self, serial: int) -> None:
        self._goals.pop(serial, None)
        if not any(self._goals.values()):
            self._send_waiting()

    def _give_up_waiting(self) -> None:
        self.get_logger().warning("a cancelled goal never ended")
        self._goals.clear()
        self._send_waiting()

    def _send_waiting(self) -> None:
        if self._cancel_timer is not None:
            self.destroy_timer(self._cancel_timer)
            self._cancel_timer = None
        waiting, self._waiting = self._waiting, None
        if waiting:
            waiting()

    def _later(self, done: Callable, token: int, response) -> None:
        """Delivers a failure after a pause, so that a retry has a chance to fare better."""
        if done == self._follow_done:  # retries at its own pace, the person walks on
            done(token, response)
            return

        def fire() -> None:
            self.destroy_timer(timer)
            done(token, response)

        timer = self.create_timer(self._retry_delay, fire)

    def _navigate_done(self, token: int, response) -> None:
        outcome = OUTCOMES.get(getattr(response, "status", None), mission.Outcome.FAILED)
        self._run(self._mission.on_navigate_done(token, outcome))

    def _follow_done(self, token: int, response) -> None:
        outcome = OUTCOMES.get(getattr(response, "status", None), mission.Outcome.FAILED)
        self._run(self._mission.on_follow_done(token, outcome))

    def _explore_done(self, token: int, response) -> None:
        outcome = OUTCOMES.get(getattr(response, "status", None), mission.Outcome.FAILED)
        complete = bool(response and response.result.complete)
        self._run(self._mission.on_explore_done(token, outcome, complete))

    def _cancel(self, everything: bool) -> None:
        self._token = None
        self._waiting = None
        self._goals = dict.fromkeys(self._goals, True)
        for handle in self._handles:
            handle.cancel_goal_async()
        self._handles.clear()
        if everything:  # an empty request cancels all goals, whoever sent them
            for client in self._cancel_all:
                if client.service_is_ready():
                    client.call_async(CancelGoal.Request())

    def _save_here(self, name: str) -> None:
        if not self._save.service_is_ready():
            self._run(self._mission.on_saved(name, False))
            return
        future = self._save.call_async(SavePlace.Request(name=name, use_current_pose=True))
        future.add_done_callback(
            lambda f: self._run(self._mission.on_saved(name, f.result().success))
        )

    # -- status ---------------------------------------------------------------------------------

    def _on_feedback(self, token: int, message) -> None:
        self._mission.on_distance(token, message.feedback.distance_remaining)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _heartbeat(self) -> None:
        self._run(self._mission.on_watch(self._now()))
        if self._mission.state in mission.ACTIVE:
            self._publish_status(force=True)

    def _publish_status(self, force: bool = False) -> None:
        m = self._mission
        state = (int(m.state), m.place, m.detail, m.person)
        if state == self._published and not force:
            return
        self._published = state
        msg = MissionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state, msg.place, msg.detail, msg.person = state
        msg.distance_remaining = float(self._mission.distance)
        self._status.publish(msg)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
