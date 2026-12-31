"""The mission node against fake Nav2, explorer and place registry."""

import gc
import itertools
import time
from pathlib import Path

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import DockRobot, NavigateToPose, Spin, UndockRobot
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from rover_interfaces.action import Explore, HandleBox
from rover_interfaces.msg import (
    ArmState,
    MissionStatus,
    Person,
    PersonArray,
    Place,
    PlaceArray,
    VoiceCommand,
)
from rover_interfaces.srv import SavePlace
from rover_mission import node as mission_node
from rover_mission.following import SHORT
from rover_mission.node import LATCHED, MissionNode

DOMAINS = itertools.count(1)


class Fakes(Node):
    def __init__(self):
        super().__init__("fakes")
        group = ReentrantCallbackGroup()
        self.said, self.statuses = [], []
        self.navigations, self.cancelled, self.searches = [], [], []
        self.trees, self.moved_goals, self.turns = [], [], []
        self.path_left = 2.5  # m
        self.speed = 0.0  # m/s, as the reports have it
        self.accepted = 0  # as in Nav2, a new navigation replaces the running one
        self.silent = 0  # so many navigations are accepted and never begun, as Nav2 can do it
        self.results = []  # what the next navigations do: "abort" or "succeed"; else they run on
        self.traffic = self.create_publisher(String, "traffic/wait_for", 10)
        self.commands = self.create_publisher(VoiceCommand, "voice/command", 10)
        self.places = self.create_publisher(PlaceArray, "places", LATCHED)
        self.create_subscription(String, "voice/say", lambda m: self.said.append(m.data), 10)
        self.create_subscription(MissionStatus, "mission/status", self.statuses.append, 20)
        self.tracks = self.create_publisher(PersonArray, "people/tracks", 10)
        self.create_subscription(PoseStamped, "goal_update", self.moved_goals.append, 10)
        self.create_service(SavePlace, "places/save", self._save, callback_group=group)
        cancel = lambda _: CancelResponse.ACCEPT  # noqa: E731
        ActionServer(
            self, NavigateToPose, "navigate_to_pose", self._drive,
            cancel_callback=cancel, callback_group=group,
        )  # fmt: skip
        ActionServer(
            self, Explore, "explore", self._search, cancel_callback=cancel, callback_group=group
        )
        self.docks, self.undocks = [], 0
        self.dock_hangs = False
        self.staging = ActionClient(self, NavigateToPose, "navigate_to_pose", callback_group=group)
        self.cancel_takes = 0.0  # s until a cancelled navigation has ended
        self.battery = self.create_publisher(BatteryState, "battery_state", 10)
        self.dock = self.create_publisher(PoseStamped, "charging_dock", LATCHED)
        ActionServer(
            self, DockRobot, "dock_robot", self._dock, cancel_callback=cancel, callback_group=group
        )
        ActionServer(self, UndockRobot, "undock_robot", self._undock, callback_group=group)
        ActionServer(self, Spin, "spin", self._turn, cancel_callback=cancel, callback_group=group)
        self.handled = []  # (task, item, x of the target)
        self.arm_hangs = False
        self.arm = self.create_publisher(ArmState, "arm/state", LATCHED)
        ActionServer(
            self,
            HandleBox,
            "arm/handle",
            self._handle,
            cancel_callback=cancel,
            callback_group=group,
        )

    def _turn(self, handle):
        self.turns.append(handle.request.target_yaw)
        while rclpy.ok():
            if handle.is_cancel_requested:
                self.cancelled.append("spin")
                handle.canceled()
                break
            time.sleep(0.05)
        return Spin.Result()

    def see(self, *people):
        message = PersonArray()
        message.robot.orientation.w = 1.0
        for number, x, y in people:
            person = Person(id=number)
            person.pose.pose.position.x, person.pose.pose.position.y = x, y
            message.people.append(person)
        self.tracks.publish(message)

    def _save(self, request, response):
        response.success = request.use_current_pose
        return response

    def _drive(self, handle):
        target = handle.request.pose.pose.position
        self.navigations.append((target.x, target.y))
        self.trees.append(handle.request.behavior_tree)
        self.accepted += 1
        mine = self.accepted
        if self.silent:
            self.silent -= 1
            while rclpy.ok() and mine == self.accepted:  # not even cancelled before the next comes
                time.sleep(0.05)
            handle.canceled() if handle.is_cancel_requested else handle.abort()
            return NavigateToPose.Result()
        scripted = self.results.pop(0) if self.results else None
        feedback = NavigateToPose.Feedback(distance_remaining=self.path_left)
        feedback.current_pose.pose.position.x = 1.0
        while rclpy.ok() and scripted is None and mine == self.accepted:
            if handle.is_cancel_requested:
                time.sleep(self.cancel_takes)
                self.cancelled.append("navigate")
                if mine != self.accepted:  # Nav2 throws out a goal that comes in the meantime
                    self.accepted += 1
                handle.canceled()
                return NavigateToPose.Result()
            handle.publish_feedback(feedback)
            time.sleep(0.05)
            feedback.current_pose.pose.position.x += 0.05 * self.speed
            feedback.distance_remaining = self.path_left
        handle.succeed() if scripted == "succeed" else handle.abort()
        return NavigateToPose.Result()

    def _search(self, handle):
        self.searches.append(handle.request.until_place)
        while rclpy.ok():
            if handle.is_cancel_requested:
                self.cancelled.append("explore")
                handle.canceled()
                break
            time.sleep(0.05)
        return Explore.Result()

    def _handle(self, handle):
        goal = handle.request
        self.handled.append((goal.task, goal.item, goal.target.pose.position.x))
        while self.arm_hangs and rclpy.ok():
            if handle.is_cancel_requested:
                self.cancelled.append("arm")
                handle.canceled()
                return HandleBox.Result()
            time.sleep(0.05)
        holding = goal.item if goal.task == HandleBox.Goal.PICK else ""
        self.arm.publish(ArmState(stowed=True, holding=holding))
        time.sleep(0.2)
        handle.succeed()
        return HandleBox.Result()

    def _dock(self, handle):
        goal = handle.request
        self.docks.append((goal.dock_type, goal.use_dock_id, goal.dock_pose.pose.position.x))
        staging = None
        if self.dock_hangs and self.cancel_takes:
            # As the docking server does it: a navigation goal of its own that it cancels, but does
            # not wait for.
            staging = self.staging.send_goal_async(NavigateToPose.Goal())
        while rclpy.ok() and self.dock_hangs:
            if handle.is_cancel_requested:
                if staging:
                    staging.result().cancel_goal_async()
                self.cancelled.append("dock")
                handle.canceled()
                return DockRobot.Result()
            time.sleep(0.05)
        self.publish_battery(0.5, BatteryState.POWER_SUPPLY_STATUS_CHARGING)
        handle.succeed()
        return DockRobot.Result(success=True)

    def _undock(self, handle):
        self.undocks += 1
        self.publish_battery(0.5, BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
        handle.succeed()
        return UndockRobot.Result(success=True)

    def publish_battery(self, percentage, status):
        self.battery.publish(BatteryState(percentage=percentage, power_supply_status=status))

    def publish_dock(self, x):
        pose = PoseStamped()
        pose.pose.position.x, pose.pose.orientation.w = x, 1.0
        self.dock.publish(pose)

    def command(self, action, place="", stops=(), item=""):
        self.commands.publish(
            VoiceCommand(action=action, place=place, confidence=0.95, stops=list(stops), item=item)
        )

    def not_understood(self, transcript):
        self.commands.publish(VoiceCommand(action=VoiceCommand.UNKNOWN, transcript=transcript))

    def publish_places(self, *places):
        message = PlaceArray()
        for name, x, source in places:
            place = Place(name=name, source=source, sign_distance=0.0 if source else 1.0)
            place.pose.position.x = x
            message.places.append(place)
        self.places.publish(message)


class Rig:
    def __init__(self):
        self.mission = MissionNode(
            parameter_overrides=[
                Parameter("retry_delay", value=0.2),
                Parameter("battery_timeout", value=1.0),
            ],
        )
        self.fakes = Fakes()
        self.executor = MultiThreadedExecutor(num_threads=6)
        self.executor.add_node(self.mission)
        self.executor.add_node(self.fakes)

    def until(self, condition, timeout=10.0):
        deadline = time.monotonic() + timeout
        while not condition():
            assert time.monotonic() < deadline, f"said={self.fakes.said}"
            self.executor.spin_once(timeout_sec=0.05)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.05)

    def state(self):
        return self.fakes.statuses[-1].state if self.fakes.statuses else None


@pytest.fixture
def rig(monkeypatch):
    # The robot runs the mission node on one thread, this rig on six. With several threads under
    # Fast DDS, rclpy's default event handlers keep the executor busy until a message is taken, and
    # callbacks starve for up to 0.3 s.
    monkeypatch.setattr(SubscriptionEventCallbacks, "create_event_handlers", lambda *_: [])
    yield from running_rig()
    gc.collect()  # frees the nodes' shared memory


def running_rig():
    # Its own domain: the nodes of the test before are still being signed off, which makes a server
    # look absent for a moment.
    rclpy.init(domain_id=next(DOMAINS))
    rig = Rig()
    rig.until(
        lambda: rig.mission._navigate.server_is_ready()
        and rig.mission._explore.server_is_ready()
        and rig.mission._dock.server_is_ready()
        and rig.mission._undock.server_is_ready()
        and rig.mission._save.service_is_ready()
        and rig.mission._spin.server_is_ready()
        and rig.fakes.tracks.get_subscription_count() > 0
        and rig.mission._moved_goal.get_subscription_count() > 0
        and all(client.service_is_ready() for client in rig.mission._cancel_all)
        and rig.fakes.commands.get_subscription_count() > 0
    )
    rig.fakes.publish_places(("home", 0.0, 2), ("area A", 3.0, 0))
    rig.until(lambda: "I found area A." in rig.fakes.said)
    yield rig
    rig.fakes.command(VoiceCommand.STOP)
    rig.fakes.accepted += 1  # ends navigations that were never begun
    rig.spin(0.3)
    rig.executor.shutdown(timeout_sec=2.0)
    # Otherwise the latched places of this test still reach the next one.
    rig.fakes.destroy_node()
    rig.mission.destroy_node()
    rclpy.shutdown()


def test_a_path_that_ends_before_the_goal_does_not_count_as_nearly_there(rig):
    rig.fakes.path_left = 0.1
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: rig.fakes.statuses and rig.fakes.statuses[-1].distance_remaining == 2.0)


def test_go_stop(rig):
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: rig.fakes.statuses and rig.fakes.statuses[-1].distance_remaining == 2.5)
    assert rig.fakes.navigations == [(3.0, 0.0)]
    before = len(rig.fakes.statuses)
    rig.spin(1.2)
    assert len(rig.fakes.statuses) - before >= 2, "status is repeated while moving"
    rig.fakes.command(VoiceCommand.STOP)
    rig.until(lambda: rig.fakes.cancelled == ["navigate"])
    rig.until(lambda: rig.state() == MissionStatus.IDLE)


def test_stop_immediately_after_go_cancels_the_goal_in_flight(rig):
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.fakes.command(VoiceCommand.STOP)
    rig.until(lambda: "Stopping." in rig.fakes.said)
    rig.spin(1.0)
    assert len(rig.fakes.cancelled) == len(rig.fakes.navigations)
    assert rig.state() == MissionStatus.IDLE


def test_a_garbled_order_is_asked_about_and_drives_after_yes(rig):
    rig.fakes.not_understood("Yes.")
    rig.fakes.not_understood("Pilted area A.")
    rig.until(lambda: "Did you mean I should go to area A?" in rig.fakes.said)
    rig.spin(0.5)
    assert rig.fakes.navigations == []
    rig.fakes.not_understood("Yes.")
    rig.until(lambda: rig.fakes.navigations == [(3.0, 0.0)])


def test_stop_drops_the_question_about_a_garbled_order(rig):
    rig.fakes.not_understood("Pilted area A.")
    rig.fakes.command(VoiceCommand.STOP)
    rig.fakes.not_understood("Yes.")
    rig.until(lambda: any("didn't catch" in text for text in rig.fakes.said))
    rig.spin(0.5)
    assert rig.fakes.navigations == []


def test_failure_is_retried_once_then_reported(rig):
    rig.fakes.results = ["abort", "abort"]
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: rig.state() == MissionStatus.FAILED)
    assert len(rig.fakes.navigations) == 2
    assert any("can't get to area A" in text for text in rig.fakes.said)


def test_unseen_place_is_searched_for_then_visited(rig):
    rig.fakes.results = ["succeed"]
    rig.fakes.command(VoiceCommand.GO_TO, "area B")
    rig.until(lambda: rig.fakes.searches == ["area B"])
    rig.fakes.publish_places(("home", 0.0, 2), ("area A", 3.0, 0), ("area B", -4.0, 0))
    rig.until(lambda: rig.state() == MissionStatus.SUCCEEDED)
    rig.until(lambda: rig.fakes.cancelled == ["explore"])
    assert rig.fakes.navigations == [(-4.0, 0.0)]
    assert "I've arrived at area B." in rig.fakes.said


# A tour of A, B and C, at x = 3, 4 and 5.
STOPS = ("area A", "area B", "area C")


def know_dock(rig):
    rig.fakes.publish_dock(-1.0)
    rig.until(lambda: rig.mission._mission._dock)  # else an order may overtake it


def know_all(rig):
    rig.fakes.publish_places(
        ("home", 0.0, 2), *((name, 3.0 + i, 0) for i, name in enumerate(STOPS))
    )
    rig.until(lambda: "I found area B and area C." in rig.fakes.said)


def test_tour_goes_on_by_itself_and_reports_the_remaining_stops(rig):
    know_all(rig)
    rig.fakes.results = ["succeed", "abort", "abort", "succeed"]
    rig.fakes.command(VoiceCommand.GO_TO, "area A", STOPS)
    rig.until(lambda: rig.state() == MissionStatus.SUCCEEDED)
    assert [x for x, _ in rig.fakes.navigations] == [3.0, 4.0, 4.0, 5.0]
    assert "I'm skipping area B." in rig.fakes.said
    seen = [(s.place, tuple(s.remaining)) for s in rig.fakes.statuses if s.place]
    assert list(dict.fromkeys(seen)) == [
        ("area A", ("area B", "area C")),
        ("area B", ("area C",)),
        ("area C", ()),
    ]


def test_stop_during_a_tour_leaves_nothing_to_drive_to(rig):
    know_all(rig)
    rig.fakes.results = ["succeed"]
    rig.fakes.command(VoiceCommand.GO_TO, "area A", STOPS)
    rig.until(lambda: len(rig.fakes.navigations) == 2)
    rig.fakes.command(VoiceCommand.STOP)
    rig.until(lambda: rig.fakes.cancelled == ["navigate"])
    rig.fakes.command(VoiceCommand.RESUME)
    rig.spin(1.0)
    assert len(rig.fakes.navigations) == 2
    assert rig.state() == MissionStatus.IDLE
    assert list(rig.fakes.statuses[-1].remaining) == []


def test_stop_as_a_stop_is_reached_ends_a_patrol(rig):
    know_all(rig)
    rig.fakes.results = ["succeed"] * 40
    rig.fakes.command(VoiceCommand.PATROL)
    rig.until(lambda: len(rig.fakes.navigations) >= 5)
    assert [x for x, _ in rig.fakes.navigations[:5]] == [3.0, 4.0, 5.0, 3.0, 4.0]
    rig.fakes.command(VoiceCommand.STOP)
    rig.until(lambda: rig.state() == MissionStatus.IDLE)
    rig.spin(0.3)
    driven = len(rig.fakes.navigations)
    rig.spin(1.0)
    assert len(rig.fakes.navigations) == driven
    assert rig.state() == MissionStatus.IDLE


def test_pause_and_carry_on_keep_the_remaining_stops(rig):
    know_all(rig)
    rig.fakes.command(VoiceCommand.GO_TO, "area A", STOPS)
    rig.until(lambda: len(rig.fakes.navigations) == 1)
    rig.fakes.command(VoiceCommand.PAUSE)
    rig.until(lambda: rig.state() == MissionStatus.PAUSED)
    assert list(rig.fakes.statuses[-1].remaining) == ["area B", "area C"]
    rig.until(lambda: rig.fakes.cancelled == ["navigate"])
    rig.fakes.results = ["succeed"] * 3
    rig.fakes.command(VoiceCommand.RESUME)
    rig.until(lambda: rig.state() == MissionStatus.SUCCEEDED)
    assert [x for x, _ in rig.fakes.navigations] == [3.0, 3.0, 4.0, 5.0]


def test_unknown_name_during_a_tour_changes_nothing(rig):
    know_all(rig)
    rig.fakes.command(VoiceCommand.GO_TO, "area A", STOPS)
    rig.until(lambda: len(rig.fakes.navigations) == 1)
    rig.fakes.command(VoiceCommand.UNKNOWN, "kitchen")
    rig.until(lambda: "I don't know a place called kitchen." in rig.fakes.said)
    rig.spin(0.5)
    assert len(rig.fakes.navigations) == 1 and rig.fakes.cancelled == []
    assert list(rig.fakes.statuses[-1].remaining) == ["area B", "area C"]


def test_remember_calls_the_registry(rig):
    rig.fakes.command(VoiceCommand.REMEMBER, "kitchen")
    rig.until(lambda: "Got it. This is kitchen." in rig.fakes.said)


def test_stop_also_cancels_goals_sent_by_others(rig):
    console = ActionClient(rig.fakes, NavigateToPose, "navigate_to_pose")
    rig.until(console.server_is_ready)
    console.send_goal_async(NavigateToPose.Goal())
    rig.until(lambda: len(rig.fakes.navigations) == 1)
    rig.fakes.command(VoiceCommand.STOP)
    rig.until(lambda: rig.fakes.cancelled == ["navigate"])


@pytest.mark.parametrize("silent", [1, 2])
def test_a_goal_that_nav2_lost_is_sent_again(rig, monkeypatch, silent):
    """The robot stood for 150 s: accepted while the last goal ended, and never begun."""
    monkeypatch.setattr(mission_node, "SILENT", 0.4)
    rig.fakes.silent = silent
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: len(rig.fakes.navigations) == silent + 1)
    assert len(set(rig.fakes.navigations)) == 1
    # From this one it hears, so it is left alone, and the end of the lost ones changes nothing.
    rig.spin(1.5)
    assert len(rig.fakes.navigations) == silent + 1
    assert rig.state() == MissionStatus.NAVIGATING
    rig.fakes.command(VoiceCommand.STOP)
    rig.until(lambda: rig.fakes.cancelled == ["navigate"])


def test_a_goal_lost_every_time_is_a_failure_like_any_other(rig, monkeypatch):
    monkeypatch.setattr(mission_node, "SILENT", 0.4)
    rig.fakes.silent = 100
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: rig.state() == MissionStatus.FAILED, timeout=20.0)
    # The mission tries every goal twice, and each of them is sent three times.
    assert len(rig.fakes.navigations) == 2 * (1 + mission_node.SENT_AGAIN)


def test_a_lost_goal_is_not_sent_again_after_a_stop(rig, monkeypatch):
    monkeypatch.setattr(mission_node, "SILENT", 0.8)
    rig.fakes.silent = 1
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: len(rig.fakes.navigations) == 1)
    rig.fakes.command(VoiceCommand.STOP)
    rig.until(lambda: rig.state() == MissionStatus.IDLE)
    rig.spin(2.0)
    assert len(rig.fakes.navigations) == 1


def test_a_robot_that_stands_on_its_way_tries_again_and_then_says_so(rig, monkeypatch):
    """It stood for 240 s without a word: Nav2 reported on the drive all the time, but was stuck."""
    monkeypatch.setattr(mission_node, "STANDS", 1.0)
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: rig.state() == MissionStatus.FAILED, timeout=20.0)
    assert len(rig.fakes.navigations) == 2
    assert any("can't get to area A" in text for text in rig.fakes.said)
    rig.until(lambda: rig.fakes.cancelled == ["navigate"] * 2)


def test_a_robot_that_moves_is_left_alone(rig, monkeypatch):
    monkeypatch.setattr(mission_node, "STANDS", 1.0)
    rig.fakes.speed = 0.5
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.spin(3.0)
    assert len(rig.fakes.navigations) == 1
    assert rig.state() == MissionStatus.NAVIGATING


def test_who_waits_for_another_robot_is_not_given_up(rig, monkeypatch):
    monkeypatch.setattr(mission_node, "STANDS", 1.0)
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: len(rig.fakes.navigations) == 1)
    rig.spin(0.3)
    for _ in range(15):  # 3 s
        rig.fakes.traffic.publish(String(data="robot two"))
        rig.spin(0.2)
    assert rig.state() == MissionStatus.NAVIGATING
    assert len(rig.fakes.navigations) == 1 and rig.fakes.said[-1] == "I'm waiting for robot two."
    rig.fakes.traffic.publish(String())
    rig.until(lambda: len(rig.fakes.navigations) == 2)


def test_who_works_at_a_pile_is_not_given_up(rig, monkeypatch):
    monkeypatch.setattr(mission_node, "STANDS", 1.0)
    rig.fakes.arm_hangs = True
    rig.fakes.publish_places(("home", 0.0, 2), ("area A", 3.0, 0), ("pick-up table", 1.0, 0))
    rig.fakes.arm.publish(ArmState(stowed=True))
    rig.until(lambda: rig.mission._mission.has_arm and rig.mission._arm.server_is_ready())
    rig.fakes.command(VoiceCommand.DELIVER, "area A", item="red box")
    rig.until(lambda: rig.mission._standing)
    rig.fakes.path_left = 0.3  # from here on it is the arm's work
    rig.until(lambda: rig.fakes.handled)
    rig.spin(3.0)
    assert rig.state() == MissionStatus.HANDLING
    assert len(rig.fakes.navigations) == 1 and "arm" not in rig.fakes.cancelled


def test_a_replanned_goal_replaces_the_running_one_and_is_tracked(rig):
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: len(rig.fakes.navigations) == 1)
    rig.fakes.publish_places(("home", 0.0, 2), ("area A", 5.0, 0))
    rig.until(lambda: rig.fakes.navigations[-1] == (5.0, 0.0), timeout=2.0)
    rig.spin(0.5)
    assert rig.fakes.cancelled == []
    assert rig.state() == MissionStatus.NAVIGATING
    assert list(rig.mission._goals.values()) == [False], "only the new goal is outstanding"
    # The next command still waits for the running goal to be cancelled.
    rig.fakes.command(VoiceCommand.RETURN_HOME)
    rig.until(lambda: rig.fakes.navigations[-1] == (0.0, 0.0), timeout=2.0)
    assert rig.fakes.cancelled == ["navigate"]


def follow(rig, distance):
    rig.fakes.see((7, distance, 0.0))
    rig.spin(0.3)
    rig.fakes.command(VoiceCommand.FOLLOW)
    rig.until(lambda: rig.state() == MissionStatus.FOLLOWING)
    rig.fakes.see((7, distance, 0.0))


def test_following_drives_after_a_moving_goal_with_its_own_tree(rig):
    follow(rig, 3.0)
    rig.until(lambda: len(rig.fakes.navigations) == 1)
    assert rig.fakes.navigations[0][0] == pytest.approx(3.0 - SHORT)
    assert rig.fakes.trees[0].endswith("behavior_trees/follow.xml")
    assert Path(rig.fakes.trees[0]).is_file()
    assert "Following the person ahead, three metres away." in rig.fakes.said
    rig.fakes.see((7, 3.4, 0.0))
    rig.until(lambda: len(rig.fakes.moved_goals) > 1)
    assert rig.fakes.moved_goals[-1].pose.position.x == pytest.approx(3.4 - SHORT)
    assert len(rig.fakes.navigations) == 1, "the goal moves, it is not sent again"
    rig.until(lambda: rig.fakes.statuses[-1].person == 7)
    rig.until(lambda: rig.fakes.statuses[-1].distance_remaining == pytest.approx(3.4))


def test_stop_ends_a_search(rig):
    follow(rig, 1.5)
    rig.fakes.see()
    rig.until(lambda: rig.fakes.turns)
    rig.fakes.command(VoiceCommand.STOP)
    rig.until(lambda: "spin" in rig.fakes.cancelled)
    rig.until(lambda: rig.state() == MissionStatus.IDLE)
    rig.fakes.see((7, 3.0, 0.0))
    rig.spin(0.5)
    assert rig.fakes.navigations == [] and len(rig.fakes.turns) == 1


def test_going_somewhere_else_waits_until_following_has_ended(rig):
    follow(rig, 3.0)
    rig.until(lambda: len(rig.fakes.navigations) == 1)
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: len(rig.fakes.navigations) == 2)
    assert rig.fakes.cancelled == ["navigate"]
    assert rig.fakes.navigations[1] == (3.0, 0.0) and rig.fakes.trees[1] == ""


def test_a_silent_camera_ends_following(rig):
    follow(rig, 3.0)
    rig.until(lambda: rig.state() == MissionStatus.FAILED, timeout=6.0)
    rig.until(lambda: rig.fakes.cancelled == ["navigate"])


def test_a_delivery_drives_picks_drives_and_places(rig):
    rig.fakes.results = ["succeed", "succeed"]
    rig.fakes.publish_places(("home", 0.0, 2), ("area A", 3.0, 0), ("pick-up table", 1.0, 0))
    rig.fakes.arm.publish(ArmState(stowed=True))
    rig.until(lambda: rig.mission._mission.has_arm and rig.mission._arm.server_is_ready())
    rig.fakes.command(VoiceCommand.DELIVER, "area A", item="red box")
    rig.until(lambda: "The red box is at area A." in rig.fakes.said)
    assert rig.fakes.navigations == [(1.0, 0.0), (3.0, 0.0)]
    (picked, item, table), (placed, _, x) = rig.fakes.handled
    assert (picked, item, placed) == (HandleBox.Goal.PICK, "red box", HandleBox.Goal.PLACE)
    # Signs stand 1 m ahead: the table is there. The arm finds the square before the other one.
    assert table == pytest.approx(2.0)
    assert x == pytest.approx(4.0)


def test_the_arm_is_folded_before_driving(rig):
    rig.fakes.arm.publish(ArmState(stowed=False))
    rig.until(lambda: not rig.mission._stowed and rig.mission._arm.server_is_ready())
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: rig.fakes.navigations == [(3.0, 0.0)])
    assert [task for task, _, _ in rig.fakes.handled] == [HandleBox.Goal.STOW]


def test_stop_freezes_the_arm_and_the_base(rig):
    rig.fakes.arm_hangs = True
    rig.fakes.arm.publish(ArmState(stowed=False, holding="red box"))
    rig.until(lambda: not rig.mission._stowed and rig.mission._arm.server_is_ready())
    follow(rig, 3.0)
    rig.until(lambda: rig.fakes.handled)  # it folds the arm before it drives
    rig.fakes.command(VoiceCommand.STOP)
    rig.until(lambda: rig.fakes.cancelled == ["arm"])
    rig.until(lambda: rig.state() == MissionStatus.IDLE)
    rig.fakes.see((7, 3.0, 0.0))
    rig.spin(0.5)
    assert rig.fakes.navigations == [] and len(rig.fakes.handled) == 1


def test_following_folds_the_arm_first_and_keeps_the_box(rig):
    rig.fakes.arm.publish(ArmState(stowed=False, holding="red box"))
    rig.until(lambda: not rig.mission._stowed and rig.mission._arm.server_is_ready())
    follow(rig, 3.0)
    rig.until(lambda: len(rig.fakes.navigations) == 1)
    assert [task for task, _, _ in rig.fakes.handled] == [HandleBox.Goal.STOW]
    assert rig.fakes.trees[0].endswith("follow.xml")


def test_go_charge_docks_and_the_next_drive_undocks_first(rig):
    rig.fakes.results = ["succeed"]
    know_dock(rig)
    rig.fakes.command(VoiceCommand.CHARGE)
    rig.until(lambda: rig.state() == MissionStatus.CHARGING)
    assert rig.fakes.docks == [("charging_dock", False, -1.0)]
    rig.until(lambda: rig.mission._mission._on_charger)
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: rig.state() == MissionStatus.SUCCEEDED)
    assert rig.fakes.undocks == 1
    assert rig.fakes.navigations == [(3.0, 0.0)]


def test_following_from_the_charger_undocks_first(rig):
    know_dock(rig)
    rig.fakes.command(VoiceCommand.CHARGE)
    rig.until(lambda: rig.mission._mission._on_charger)
    rig.until(lambda: rig.state() == MissionStatus.CHARGING)
    rig.fakes.see((7, 3.0, 0.0))
    rig.spin(0.3)
    rig.fakes.command(VoiceCommand.FOLLOW)
    rig.until(lambda: rig.state() == MissionStatus.FOLLOWING)
    assert rig.fakes.undocks == 1 and rig.fakes.navigations == []
    rig.fakes.see((7, 3.0, 0.0))
    rig.until(lambda: len(rig.fakes.navigations) == 1)
    assert rig.fakes.trees[0].endswith("follow.xml")


def test_stop_cancels_the_docking(rig):
    rig.fakes.dock_hangs = True
    know_dock(rig)
    rig.fakes.command(VoiceCommand.CHARGE)
    rig.until(lambda: len(rig.fakes.docks) == 1)
    rig.fakes.command(VoiceCommand.STOP)
    rig.until(lambda: rig.fakes.cancelled == ["dock"])
    rig.until(lambda: rig.state() == MissionStatus.IDLE)
    rig.spin(0.5)
    assert len(rig.fakes.docks) == 1, "and does not try again"


def test_a_goal_during_the_staging_drive_waits_until_nav2_is_free(rig):
    rig.fakes.dock_hangs, rig.fakes.cancel_takes = True, 0.5
    know_dock(rig)
    rig.fakes.command(VoiceCommand.CHARGE)
    rig.until(lambda: rig.fakes.navigations == [(0.0, 0.0)] and rig.mission._navigating)
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: rig.fakes.navigations[-1] == (3.0, 0.0))
    rig.spin(1.0)
    assert rig.fakes.cancelled == ["dock", "navigate"]
    assert rig.fakes.navigations == [(0.0, 0.0), (3.0, 0.0)]
    assert not any("snag" in text for text in rig.fakes.said)
    assert rig.state() == MissionStatus.NAVIGATING


def test_a_battery_that_falls_silent_is_noticed(rig):
    rig.fakes.publish_battery(0.5, BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
    rig.until(lambda: rig.mission._mission._level == 0.5)
    rig.until(lambda: "I can't read my battery any more." in rig.fakes.said, timeout=4.0)
    assert rig.mission._mission._level is None


def test_an_old_battery_level_is_ignored(rig):
    know_dock(rig)
    old = BatteryState(percentage=0.1)
    old.header.stamp = (rig.fakes.get_clock().now() - Duration(seconds=30)).to_msg()
    rig.fakes.battery.publish(old)
    rig.spin(0.5)
    assert rig.mission._mission._level is None and rig.fakes.docks == []


def test_a_battery_that_is_not_measured_is_ignored(rig):
    rig.fakes.publish_battery(float("nan"), BatteryState.POWER_SUPPLY_STATUS_UNKNOWN)
    rig.spin(0.3)
    assert rig.mission._mission._level is None


def test_a_low_battery_interrupts_the_drive(rig):
    know_dock(rig)
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: len(rig.fakes.navigations) == 1)
    rig.fakes.publish_battery(0.15, BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
    rig.until(lambda: rig.state() == MissionStatus.CHARGING)
    assert rig.fakes.cancelled == ["navigate"]
    assert any("battery is low, at 15 percent" in text for text in rig.fakes.said)


def test_a_patrol_charges_and_goes_on_with_the_stop_it_was_heading_for(rig):
    know_all(rig)
    know_dock(rig)
    rig.fakes.results = ["succeed"]
    rig.fakes.command(VoiceCommand.PATROL, "area A", STOPS)
    rig.until(lambda: len(rig.fakes.navigations) == 2)
    rig.fakes.publish_battery(0.15, BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
    rig.until(lambda: rig.state() == MissionStatus.CHARGING)
    rig.fakes.publish_battery(1.0, BatteryState.POWER_SUPPLY_STATUS_CHARGING)
    rig.until(lambda: len(rig.fakes.navigations) == 3)
    assert rig.fakes.undocks == 1
    assert [x for x, _ in rig.fakes.navigations] == [3.0, 4.0, 4.0]
    rig.until(lambda: rig.state() == MissionStatus.NAVIGATING)
    status = rig.fakes.statuses[-1]
    assert (status.place, list(status.remaining)) == ("area B", ["area C", "area A"])


def test_a_delivery_from_the_charger_undocks_first(rig):
    rig.fakes.results = ["succeed", "succeed"]
    rig.fakes.publish_places(("home", 0.0, 2), ("area A", 3.0, 0), ("pick-up table", 1.0, 0))
    rig.fakes.arm.publish(ArmState(stowed=True))
    rig.fakes.publish_battery(0.9, BatteryState.POWER_SUPPLY_STATUS_CHARGING)
    rig.until(lambda: rig.mission._mission.has_arm and rig.mission._mission._on_charger)
    rig.until(rig.mission._arm.server_is_ready)
    rig.fakes.command(VoiceCommand.DELIVER, "area A", item="red box")
    rig.until(lambda: "The red box is at area A." in rig.fakes.said)
    assert rig.fakes.undocks == 1
    assert rig.fakes.navigations == [(1.0, 0.0), (3.0, 0.0)]


def test_a_failed_navigation_on_the_diagnostics_stops_the_robot(rig):
    diagnostics = rig.fakes.create_publisher(DiagnosticArray, "/diagnostics", 10)
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: rig.fakes.navigations)
    rig.until(lambda: diagnostics.get_subscription_count() > 0)
    status = DiagnosticStatus(name="diagnostics: Navigation", level=DiagnosticStatus.ERROR)
    diagnostics.publish(DiagnosticArray(status=[status]))
    rig.until(lambda: any("navigation has failed" in text for text in rig.fakes.said))
    rig.until(lambda: rig.fakes.cancelled)
    assert rig.fakes.statuses[-1].state == MissionStatus.FAILED


def test_in_a_fleet_an_order_from_before_the_stop_is_ignored():
    """The two come on different topics, so the older one can arrive last."""
    rclpy.init(domain_id=next(DOMAINS))
    node = MissionNode(parameter_overrides=[Parameter("fleet_command_topic", value="/everybody")])
    done = []
    node._mission.on_command = lambda action, *_: done.append(action) or []

    def order(action, stamp):
        message = VoiceCommand(action=action, place="area A")
        message.header.stamp = stamp.to_msg()
        return message

    before = node.get_clock().now()
    node._on_everybody(order(VoiceCommand.STOP, before))
    node._on_command(order(VoiceCommand.GO_TO, before))
    assert done == [VoiceCommand.STOP]
    node._on_command(order(VoiceCommand.GO_TO, node.get_clock().now()))
    assert done == [VoiceCommand.STOP, VoiceCommand.GO_TO]
    node.destroy_node()
    rclpy.shutdown()
    gc.collect()
