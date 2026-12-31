"""Decides what the robot does: goals for Nav2, the explorer, the dock and the arm."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass
from functools import partial
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import DockRobot, NavigateToPose, Spin, UndockRobot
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
from std_msgs.msg import Bool, Empty, String

from rover_interfaces.action import Explore, HandleBox
from rover_interfaces.msg import (
    ArmState,
    MissionStatus,
    PersonArray,
    Place,
    PlaceArray,
    VoiceCommand,
)
from rover_interfaces.srv import SavePlace
from rover_mission import following, mission

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
CANCEL_TIMEOUT = 3.0  # s
# Nav2 can lose a goal that comes in just when the last one ends: accepted, but never begun. From
# one that it drives to it reports 100 times a second, by the clock on the wall. So this is long,
# also in a simulator that is slower than that clock.
SILENT = 5.0  # s without a report since the goal was accepted
SENT_AGAIN = 2  # times, at most
# Nav2 waits for a person on the goal for 60 s and gives up a blocked way after about 70 s. Whoever
# stands longer is stuck in a way nobody has thought of.
STANDS = 120.0  # s on one spot during a drive after which it counts as failed
MOVED, TURNED = 0.1, 0.2  # m and rad that are more than standing
TURN_TIMEOUT = 30  # s for one full turn
CANCELLABLE = ("dock_robot", "undock_robot", "navigate_to_pose", "explore", "spin", "arm/handle")
ON_CHARGER = (BatteryState.POWER_SUPPLY_STATUS_CHARGING, BatteryState.POWER_SUPPLY_STATUS_FULL)
UNFINISHED = (
    GoalStatus.STATUS_ACCEPTED,
    GoalStatus.STATUS_EXECUTING,
    GoalStatus.STATUS_CANCELING,
)
NAVIGATION_CHECK = "diagnostics: Navigation"  # of rover_diagnostics
TRAFFIC_TIMEOUT = 3.0  # s without news from the traffic node after which nobody waits
PUT_DOWN = 0.58  # m ahead of the robot, where there is no sign
SIGN_GAP = 0.22  # m between the sign of the charging station and a box put down there
OUTCOMES = {
    GoalStatus.STATUS_SUCCEEDED: mission.Outcome.SUCCEEDED,
    GoalStatus.STATUS_CANCELED: mission.Outcome.CANCELED,
}


@dataclass
class Unheard:
    """A navigation goal on which Nav2 has not reported yet."""

    serial: int
    goal: NavigateToPose.Goal
    token: int
    done: Callable
    again: int  # so many times it was sent again
    handle: object = None  # as soon as it is accepted
    accepted: Time | None = None


@dataclass
class Standing:
    """Where the robot is on its drive, and since when."""

    token: int
    x: float
    y: float
    yaw: float
    since: Time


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
        self._spin = ActionClient(self, Spin, "spin")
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
        # With several robots: "stop" is for all of them, and only one may use a narrow aisle.
        if everybody := self.declare_parameter("fleet_command_topic", "").value:
            self.create_subscription(VoiceCommand, everybody, self._on_everybody, 10)
            self.create_subscription(
                Empty, "voice/other_order", lambda _: self._mission.on_other_order(), 10
            )
        self.create_subscription(String, "traffic/wait_for", self._on_traffic, 10)
        self._traffic_heard: Time | None = None
        self._in_a_fleet = bool(everybody)
        self._stopped_at = 0  # ns
        self.create_subscription(PlaceArray, "inventory/goods", self._on_goods, LATCHED)
        # Nav2's tree for a moving goal listens to goal_update.
        self._moved_goal = self.create_publisher(PoseStamped, "goal_update", 10)
        self._follow_tree = str(
            Path(get_package_share_directory("rover_navigation")) / "behavior_trees/follow.xml"
        )
        self.create_subscription(PersonArray, "people/tracks", self._on_people, 10)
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
        self.create_subscription(
            Bool, "localisation/lost", lambda m: self._run(self._mission.on_lost(m.data)), LATCHED
        )
        self.create_subscription(
            Bool, "sensors/blind", lambda m: self._run(self._mission.on_blind(m.data)), LATCHED
        )
        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 10)
        self.create_timer(period, self._heartbeat)

        self._token: int | None = None  # of the goal that may still be running
        self._handles: list = []
        # Goals sent whose end has not been reported (serial -> cancel requested), and the goal
        # waiting for the cancelled ones. Nav2 drops a new goal that arrives while the previous one
        # is still being cancelled; a goal that merely replaces a running one is sent at once.
        self._goals: dict[int, bool] = {}
        self._serial = 0
        self._unheard: Unheard | None = None  # the navigation goal Nav2 has not reported on yet
        self._standing: Standing | None = None
        self._waiting: Callable[[], None] | None = None
        self._cancel_timer = None
        self._settling = False  # cancelled something, and nothing has been sent since
        self._navigating = False  # Nav2 has a goal, whoever sent it
        self._battery_heard: Time | None = None
        self._published: tuple | None = None
        self._publish_status()

    # -- inputs ---------------------------------------------------------------------------------

    def _on_command(self, msg: VoiceCommand) -> None:
        if self._in_a_fleet:
            # Orders and stops arrive on different topics here, and may cross on the way.
            given = Time.from_msg(msg.header.stamp).nanoseconds
            if msg.action == VoiceCommand.STOP:
                self._stopped_at = self.get_clock().now().nanoseconds
            elif 0 < given < self._stopped_at:
                self.get_logger().info(f"'{msg.transcript}' was given before the stop: ignored")
                return
        self._run(
            self._mission.on_command(
                msg.action,
                msg.place,
                msg.confidence,
                msg.stops,
                msg.item,
                msg.transcript,
                self._now(),
            )
        )

    def _on_everybody(self, msg: VoiceCommand) -> None:
        if msg.action == VoiceCommand.STOP:
            self._on_command(msg)

    def _on_traffic(self, msg: String) -> None:
        self._traffic_heard = self.get_clock().now()
        self._run(self._mission.on_traffic(msg.data))

    def _on_arm(self, msg: ArmState) -> None:
        self._stowed = msg.stowed
        self._run(self._mission.on_arm(msg.holding))

    def _on_diagnostics(self, msg: DiagnosticArray) -> None:
        for status in msg.status:
            if status.name == NAVIGATION_CHECK:
                works = status.level < DiagnosticStatus.ERROR  # a warning: it is still starting
                self._run(self._mission.on_navigation(works))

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
        self._run(self._mission.on_places([self._place_of(place) for place in msg.places]))

    @staticmethod
    def _place_of(msg: Place) -> mission.Place:
        spot, turn = msg.pose.position, msg.pose.orientation
        yaw = 2.0 * math.atan2(turn.z, turn.w)
        return mission.Place(msg.name, spot.x, spot.y, yaw, msg.source, msg.sign_distance)

    def _on_goods(self, msg: PlaceArray) -> None:
        self._run(
            self._mission.on_goods(
                [
                    mission.Place(
                        place.name,
                        place.pose.position.x,
                        place.pose.position.y,
                        2.0 * math.atan2(place.pose.orientation.z, place.pose.orientation.w),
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
                    goal.dock_pose = self._pose(pose.x, pose.y, pose.yaw)
                    self._send(self._dock, goal, token, self._dock_done)
                case mission.Undock(token):
                    goal = UndockRobot.Goal(dock_type=self._dock_type)
                    self._send(self._undock, goal, token, self._undock_done)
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
                case mission.Handle(token, pick, item, place, here, last):
                    goal = HandleBox.Goal(task=0 if pick else 1, item=item, has_target=bool(place))
                    goal.here, goal.last_try = here, last
                    if place:  # in front of where the robot stands when it has arrived
                        # An area has a square on the floor before its sign, the charger has none.
                        goal.at_sign = bool(
                            not pick and place.sign and place.name != mission.STATION
                        )
                        gap = 0.0 if pick or goal.at_sign else SIGN_GAP
                        ahead = place.sign - gap if place.sign else PUT_DOWN
                        goal.target.pose.orientation.z = math.sin(place.yaw / 2)
                        goal.target.pose.orientation.w = math.cos(place.yaw / 2)
                        goal.target.header.frame_id = self._map_frame
                        goal.target.pose.position.x = place.x + ahead * math.cos(place.yaw)
                        goal.target.pose.position.y = place.y + ahead * math.sin(place.yaw)
                    self._send(self._arm, goal, token, self._handle_done)
                case mission.SaveHere(name):
                    self._save_here(name)
        self._publish_status()

    def _send_navigate(self, token: int, place: mission.Place) -> None:
        goal = NavigateToPose.Goal(pose=self._pose(place.x, place.y, place.yaw))
        self._target = place.x, place.y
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
        if self._has_to_wait():
            self._waiting = partial(self._send, client, goal, token, done)
            if self._cancel_timer is None:
                self._cancel_timer = self.create_timer(CANCEL_TIMEOUT, self._give_up_waiting)
            return
        self._settling = False
        if not client.server_is_ready():
            self._later(done, token, None)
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
        self._send_now(client, goal, token, done)

    def _send_now(self, client: ActionClient, goal, token: int, done: Callable, again=0) -> None:
        self._serial += 1
        self._goals[self._serial] = False
        self._unheard = feedback = None
        if client is self._navigate:
            self._unheard = Unheard(self._serial, goal, token, done, again)
            feedback = partial(self._on_feedback, self._serial, token, done)
        future = client.send_goal_async(goal, feedback_callback=feedback)
        future.add_done_callback(partial(self._on_accepted, self._serial, token, done))

    def _look_for_lost_goal(self) -> None:
        lost = self._unheard
        if not (lost and lost.handle and self._older(lost.accepted, SILENT)):
            return
        self._unheard = None
        if lost.token != self._token:
            return
        # Its end is not waited for: Nav2 ends a lost goal only when the next one comes.
        self._goals.pop(lost.serial, None)
        self._handles.remove(lost.handle)
        lost.handle.cancel_goal_async()
        if lost.again < SENT_AGAIN:
            self.get_logger().warning("Nav2 accepted a goal but never began, sending it again")
            self._send_now(self._navigate, lost.goal, lost.token, lost.done, lost.again + 1)
        else:
            self.get_logger().error("Nav2 accepts goals but never begins")
            self._later(lost.done, lost.token, None)

    def _watch_standing(self, token: int, pose) -> None:
        x, y = pose.position.x, pose.position.y
        yaw = 2.0 * math.atan2(pose.orientation.z, pose.orientation.w)
        was = self._standing
        if was and was.token == token and math.dist((x, y), (was.x, was.y)) < MOVED:
            if abs(math.remainder(yaw - was.yaw, math.tau)) < TURNED:
                return
        self._standing = Standing(token, x, y, yaw, self.get_clock().now())

    def _look_for_standing_still(self) -> None:
        """Whatever the reason, the robot does not stand on its way for ever without a word."""
        stands = self._standing
        if not stands or stands.token != self._token or not self._older(stands.since, STANDS):
            return
        self._standing = None
        self.get_logger().error(f"on the way, but on one spot for {STANDS:.0f} s: giving this up")
        self._cancel(everything=False)
        self._run(self._mission.on_navigate_done(stands.token, mission.Outcome.FAILED))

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
        if self._unheard and self._unheard.serial == serial:
            self._unheard.handle, self._unheard.accepted = handle, self.get_clock().now()
        handle.get_result_async().add_done_callback(
            lambda result: self._on_result(handle, serial, token, done, result)
        )

    def _on_result(self, handle, serial: int, token: int, done: Callable, future) -> None:
        if serial not in self._goals:  # given up: another one was sent in its place
            return
        if handle in self._handles:
            self._handles.remove(handle)
        response = future.result()
        self._goal_ended(serial)
        if OUTCOMES.get(response.status) is None:
            self._later(done, token, response)
        else:
            done(token, response)

    def _goal_ended(self, serial: int) -> None:
        if self._unheard and self._unheard.serial == serial:
            self._unheard = None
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

    def _handle_done(self, token: int, response) -> None:
        outcome = OUTCOMES.get(getattr(response, "status", None), mission.Outcome.FAILED)
        result = response.result if response else HandleBox.Result()
        done = self._mission.on_handle_done(
            token, outcome, result.message, result.advice, result.item
        )
        self._run(done)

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

    def _on_feedback(self, serial: int, token: int, done: Callable, message) -> None:
        if self._unheard and self._unheard.serial == serial:
            self._unheard = None
        if done != self._navigate_done:
            return
        # The path ends before a goal that something stands on, see rover_navigation's navigate.xml.
        here = message.feedback.current_pose.pose.position
        self._watch_standing(token, message.feedback.current_pose.pose)
        straight = math.dist((here.x, here.y), self._target)
        distance = max(message.feedback.distance_remaining, straight)
        effects = self._mission.on_distance(token, distance)
        if effects:
            self._run(effects)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _heartbeat(self) -> None:
        if self._battery_heard and self._older(self._battery_heard, self._battery_timeout):
            self._battery_heard = None
            self.get_logger().warning("no battery data")
            self._run(self._mission.on_battery_lost())
        self._look_for_lost_goal()
        self._look_for_standing_still()
        self._run(self._mission.on_watch(self._now()))
        if self._traffic_heard and self._older(self._traffic_heard, TRAFFIC_TIMEOUT):
            self._traffic_heard = None
            self._run(self._mission.on_traffic(""))
        if self._mission.state in mission.ACTIVE:
            self._publish_status(force=True)

    def _publish_status(self, force: bool = False) -> None:
        now = self._mission
        state = (int(now.state), now.place, now.detail, now.remaining, now.person)
        if state == self._published and not force:
            return
        self._published = state
        msg = MissionStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state, msg.place, msg.detail, msg.remaining, msg.person = state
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
        node.destroy_node()
        rclpy.try_shutdown()
