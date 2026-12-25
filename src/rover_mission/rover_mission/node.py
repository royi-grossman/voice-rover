"""Connects the mission state machine to Nav2, the explorer, the place registry and speech."""

from __future__ import annotations

import math
from collections.abc import Callable
from functools import partial

import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from rover_interfaces.action import Explore, HandleBox
from rover_interfaces.msg import ArmState, MissionStatus, PlaceArray, VoiceCommand
from rover_interfaces.srv import SavePlace
from rover_mission import mission

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
CANCEL_TIMEOUT = 3.0  # s
SIGN = 0.8  # m ahead, the standing distance of rover_places: the front of the table
PUT_DOWN = 0.58  # m ahead of the robot, where the arm reaches the floor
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
        self._arm = ActionClient(self, HandleBox, "arm/handle")
        self._stowed = True
        self._save = self.create_client(SavePlace, "places/save")
        self._cancel_all = [
            self.create_client(CancelGoal, f"{action}/_action/cancel_goal")
            for action in ("navigate_to_pose", "explore", "arm/handle")
        ]
        self._say = self.create_publisher(String, "voice/say", 10)
        self._status = self.create_publisher(MissionStatus, "mission/status", LATCHED)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10)
        self.create_subscription(PlaceArray, "places", self._on_places, LATCHED)
        self.create_subscription(ArmState, "arm/state", self._on_arm, LATCHED)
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
        self._run(self._mission.on_command(msg.action, msg.place, msg.confidence, msg.item))

    def _on_arm(self, msg: ArmState) -> None:
        self._stowed = msg.stowed
        self._run(self._mission.on_arm(msg.holding))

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
                case mission.Handle(token, pick, item, place):
                    goal = HandleBox.Goal(task=0 if pick else 1, item=item, has_target=bool(place))
                    if place:  # in front of where the robot stands when it has arrived
                        ahead = SIGN if pick else PUT_DOWN
                        goal.target.header.frame_id = self._map_frame
                        goal.target.pose.position.x = place.x + ahead * math.cos(place.yaw)
                        goal.target.pose.position.y = place.y + ahead * math.sin(place.yaw)
                    self._send(self._arm, goal, token, self._handle_done)
                case mission.SaveHere(name):
                    self._save_here(name)
        self._publish_status()

    def _send_navigate(self, token: int, place: mission.Place) -> None:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self._map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = place.x
        goal.pose.pose.position.y = place.y
        goal.pose.pose.orientation.z = math.sin(place.yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(place.yaw / 2.0)
        self._send(self._navigate, goal, token, self._navigate_done)

    def _send(self, client: ActionClient, goal, token: int, done: Callable) -> None:
        self._token = token
        if any(self._goals.values()):
            self._waiting = partial(self._send, client, goal, token, done)
            if self._cancel_timer is None:
                self._cancel_timer = self.create_timer(CANCEL_TIMEOUT, self._give_up_waiting)
            return
        if not client.server_is_ready():
            self._later(partial(done, token, None))
            return
        if not self._stowed and client is not self._arm:
            # A stop can leave the arm stretched out: fold it before driving.
            def fold_first(token: int, response) -> None:
                if self._stowed and token == self._token:
                    self._send(client, goal, token, done)
                else:
                    done(token, None)

            self._send(self._arm, HandleBox.Goal(task=HandleBox.Goal.STOW), token, fold_first)
            return
        feedback = partial(self._on_feedback, token) if client is self._navigate else None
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
            self._later(partial(done, token, None))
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
            self._later(partial(done, token, response))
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

    def _later(self, callback: Callable[[], None]) -> None:
        """Delivers a failure after a pause, so that a retry has a chance to fare better."""

        def fire() -> None:
            self.destroy_timer(timer)
            callback()

        timer = self.create_timer(self._retry_delay, fire)

    def _navigate_done(self, token: int, response) -> None:
        outcome = OUTCOMES.get(getattr(response, "status", None), mission.Outcome.FAILED)
        self._run(self._mission.on_navigate_done(token, outcome))

    def _handle_done(self, token: int, response) -> None:
        outcome = OUTCOMES.get(getattr(response, "status", None), mission.Outcome.FAILED)
        message = response.result.message if response else ""
        self._run(self._mission.on_handle_done(token, outcome, message))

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
        effects = self._mission.on_distance(token, message.feedback.distance_remaining)
        if effects:
            self._run(effects)

    def _heartbeat(self) -> None:
        if self._mission.state in mission.ACTIVE:
            self._publish_status(force=True)

    def _publish_status(self, force: bool = False) -> None:
        state = (int(self._mission.state), self._mission.place, self._mission.detail)
        if state == self._published and not force:
            return
        self._published = state
        msg = MissionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state, msg.place, msg.detail = state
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
