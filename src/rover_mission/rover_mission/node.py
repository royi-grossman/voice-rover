"""Connects the mission state machine to Nav2, the explorer, the place registry and speech."""

from __future__ import annotations

import math
from collections.abc import Callable
from functools import partial

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import DockRobot, NavigateToPose, UndockRobot
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_action_status_default,
)
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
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
CANCELLABLE = ("dock_robot", "undock_robot", "navigate_to_pose", "explore", "arm/handle")
ON_CHARGER = (BatteryState.POWER_SUPPLY_STATUS_CHARGING, BatteryState.POWER_SUPPLY_STATUS_FULL)
UNFINISHED = (
    GoalStatus.STATUS_ACCEPTED,
    GoalStatus.STATUS_EXECUTING,
    GoalStatus.STATUS_CANCELING,
)
PUT_DOWN = 0.58  # m ahead of the robot, where there is no sign
SIGN_GAP = 0.22  # m between a sign and the box put down in front of it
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
            battery_low=self.declare_parameter("battery_low", 0.2).value,
            signs=[s for s in self.declare_parameter("sign_names", [""]).value if s],
        )
        self._retry_delay = self.declare_parameter("retry_delay", 2.0).value
        self._map_frame = self.declare_parameter("map_frame", "map").value
        self._dock_type = self.declare_parameter("dock_type", "charging_dock").value
        self._battery_timeout = self.declare_parameter("battery_timeout", 5.0).value
        period = 1.0 / self.declare_parameter("status_rate", 2.0).value

        self._navigate = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._explore = ActionClient(self, Explore, "explore")
        self._dock = ActionClient(self, DockRobot, "dock_robot")
        self._undock = ActionClient(self, UndockRobot, "undock_robot")
        self._arm = ActionClient(self, HandleBox, "arm/handle")
        self._stowed = True
        self._save = self.create_client(SavePlace, "places/save")
        self._cancel_all = [
            self.create_client(CancelGoal, f"{action}/_action/cancel_goal")
            for action in CANCELLABLE
        ]
        self._say = self.create_publisher(String, "voice/say", 10)
        self._status = self.create_publisher(MissionStatus, "mission/status", LATCHED)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10)
        self.create_subscription(PlaceArray, "places", self._on_places, LATCHED)
        self.create_subscription(PoseStamped, "charging_dock", self._on_dock, LATCHED)
        self.create_subscription(BatteryState, "battery_state", self._on_battery, 10)
        # Docking and exploring drive with navigation goals of their own, which end after them.
        self.create_subscription(
            GoalStatusArray,
            "navigate_to_pose/_action/status",
            self._on_navigation_status,
            qos_profile_action_status_default,
        )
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
        self._settling = False  # cancelled something, and nothing has been sent since
        self._navigating = False  # Nav2 has a goal, whoever sent it
        self._battery_heard: Time | None = None
        self._published: tuple | None = None
        self._publish_status()

    # -- inputs ---------------------------------------------------------------------------------

    def _on_command(self, msg: VoiceCommand) -> None:
        self._run(
            self._mission.on_command(msg.action, msg.place, msg.confidence, msg.stops, msg.item)
        )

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
                        place.sign_distance,
                    )
                    for place in msg.places
                ]
            )
        )

    def _on_dock(self, msg: PoseStamped) -> None:
        position, orientation = msg.pose.position, msg.pose.orientation
        yaw = 2.0 * math.atan2(orientation.z, orientation.w)
        self._run(
            self._mission.on_dock(mission.Place(mission.STATION, position.x, position.y, yaw))
        )

    def _on_battery(self, msg: BatteryState) -> None:
        stamp = Time.from_msg(msg.header.stamp, clock_type=self.get_clock().clock_type)
        old = stamp.nanoseconds > 0 and self._older(stamp, self._battery_timeout)
        if math.isfinite(msg.percentage) and not old:  # nan: not measured
            self._battery_heard = self.get_clock().now()
            on_charger = msg.power_supply_status in ON_CHARGER
            self._run(self._mission.on_battery(msg.percentage, on_charger))

    def _older(self, stamp: Time, seconds: float) -> bool:
        return (self.get_clock().now() - stamp).nanoseconds > seconds * 1e9

    def _on_navigation_status(self, msg: GoalStatusArray) -> None:
        self._navigating = any(goal.status in UNFINISHED for goal in msg.status_list)
        if self._waiting and not self._has_to_wait():
            self._send_waiting()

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
                case mission.Dock(token, pose):
                    goal = DockRobot.Goal(use_dock_id=False, dock_type=self._dock_type)
                    goal.dock_pose = self._stamped(pose)
                    self._send(self._dock, goal, token, self._dock_done)
                case mission.Undock(token):
                    goal = UndockRobot.Goal(dock_type=self._dock_type)
                    self._send(self._undock, goal, token, self._undock_done)
                case mission.Handle(token, pick, item, place, here, last):
                    goal = HandleBox.Goal(task=0 if pick else 1, item=item, has_target=bool(place))
                    goal.here, goal.last_try = here, last
                    if place:  # in front of where the robot stands when it has arrived
                        ahead = place.sign - (0.0 if pick else SIGN_GAP) if place.sign else PUT_DOWN
                        goal.target.header.frame_id = self._map_frame
                        goal.target.pose.position.x = place.x + ahead * math.cos(place.yaw)
                        goal.target.pose.position.y = place.y + ahead * math.sin(place.yaw)
                    self._send(self._arm, goal, token, self._handle_done)
                case mission.SaveHere(name):
                    self._save_here(name)
        self._publish_status()

    def _send_navigate(self, token: int, place: mission.Place) -> None:
        goal = NavigateToPose.Goal(pose=self._stamped(place))
        self._send(self._navigate, goal, token, self._navigate_done)

    def _stamped(self, place: mission.Place) -> PoseStamped:
        msg = PoseStamped()
        msg.header.frame_id = self._map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = place.x
        msg.pose.position.y = place.y
        msg.pose.orientation.z = math.sin(place.yaw / 2.0)
        msg.pose.orientation.w = math.cos(place.yaw / 2.0)
        return msg

    def _send(self, client: ActionClient, goal, token: int, done: Callable) -> None:
        self._token = token
        if self._has_to_wait():
            self._waiting = partial(self._send, client, goal, token, done)
            if self._cancel_timer is None:
                self._cancel_timer = self.create_timer(CANCEL_TIMEOUT, self._give_up_waiting)
            return
        self._settling = False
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
        if not self._has_to_wait():
            self._send_waiting()

    def _has_to_wait(self) -> bool:
        return any(self._goals.values()) or (self._settling and self._navigating)

    def _give_up_waiting(self) -> None:
        self.get_logger().warning("a cancelled goal never ended")
        self._goals.clear()
        self._settling = False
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
        result = response.result if response else HandleBox.Result()
        self._run(self._mission.on_handle_done(token, outcome, result.message, result.advice))

    def _explore_done(self, token: int, response) -> None:
        outcome = OUTCOMES.get(getattr(response, "status", None), mission.Outcome.FAILED)
        complete = bool(response and response.result.complete)
        self._run(self._mission.on_explore_done(token, outcome, complete))

    def _dock_done(self, token: int, response) -> None:
        outcome = OUTCOMES.get(getattr(response, "status", None), mission.Outcome.FAILED)
        self._run(self._mission.on_dock_done(token, outcome))

    def _undock_done(self, token: int, response) -> None:
        outcome = OUTCOMES.get(getattr(response, "status", None), mission.Outcome.FAILED)
        self._run(self._mission.on_undock_done(token, outcome))

    def _cancel(self, everything: bool) -> None:
        self._token = None
        self._waiting = None
        self._settling = True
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
        if self._battery_heard and self._older(self._battery_heard, self._battery_timeout):
            self._battery_heard = None
            self.get_logger().warning("no battery data")
            self._run(self._mission.on_battery_lost())
        if self._mission.state in mission.ACTIVE:
            self._publish_status(force=True)

    def _publish_status(self, force: bool = False) -> None:
        now = self._mission
        state = (int(now.state), now.place, now.detail, now.remaining)
        if state == self._published and not force:
            return
        self._published = state
        msg = MissionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state, msg.place, msg.detail, msg.remaining = state
        msg.distance_remaining = float(now.distance)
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
