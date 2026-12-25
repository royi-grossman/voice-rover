"""The mission node against fake Nav2, explorer and place registry."""

import time
from pathlib import Path

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String

from rover_interfaces.action import Explore
from rover_interfaces.msg import (
    MissionStatus,
    Person,
    PersonArray,
    Place,
    PlaceArray,
    VoiceCommand,
)
from rover_interfaces.srv import SavePlace
from rover_mission.node import LATCHED, MissionNode


class Fakes(Node):
    def __init__(self):
        super().__init__("fakes")
        group = ReentrantCallbackGroup()
        self.said, self.statuses = [], []
        self.navigations, self.cancelled, self.searches = [], [], []
        self.trees, self.moved_goals, self.turns = [], [], []
        self.accepted = 0  # as in Nav2, a new navigation replaces the running one
        self.results = []  # what the next navigations do: "abort" or "succeed"; else they run on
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

        ActionServer(self, Spin, "spin", self._turn, cancel_callback=cancel, callback_group=group)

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
        scripted = self.results.pop(0) if self.results else None
        feedback = NavigateToPose.Feedback(distance_remaining=2.5)
        while rclpy.ok() and scripted is None and mine == self.accepted:
            if handle.is_cancel_requested:
                self.cancelled.append("navigate")
                handle.canceled()
                return NavigateToPose.Result()
            handle.publish_feedback(feedback)
            time.sleep(0.05)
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

    def command(self, action, place=""):
        self.commands.publish(VoiceCommand(action=action, place=place, confidence=0.95))

    def publish_places(self, *places):
        message = PlaceArray()
        for name, x, source in places:
            place = Place(name=name, source=source)
            place.pose.position.x = x
            message.places.append(place)
        self.places.publish(message)


class Rig:
    def __init__(self):
        self.mission = MissionNode(
            parameter_overrides=[Parameter("retry_delay", value=0.2)],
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
def rig():
    rclpy.init()
    rig = Rig()
    rig.until(
        lambda: rig.mission._navigate.server_is_ready()
        and rig.mission._explore.server_is_ready()
        and rig.mission._save.service_is_ready()
        and rig.mission._spin.server_is_ready()
        and rig.fakes.tracks.get_subscription_count() > 0
        and rig.mission._moved_goal.get_subscription_count() > 0
        and rig.fakes.commands.get_subscription_count() > 0
    )
    rig.fakes.publish_places(("home", 0.0, 2), ("area A", 3.0, 0))
    rig.until(lambda: "I found area A." in rig.fakes.said)
    yield rig
    rig.fakes.command(VoiceCommand.STOP)
    rig.spin(0.3)
    rig.executor.shutdown(timeout_sec=2.0)
    rclpy.shutdown()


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
    assert rig.fakes.navigations[0][0] == pytest.approx(1.9)
    assert rig.fakes.trees[0].endswith("behavior_trees/follow.xml")
    assert Path(rig.fakes.trees[0]).is_file()
    assert "Following the person ahead, three metres away." in rig.fakes.said
    rig.fakes.see((7, 3.4, 0.0))
    rig.until(lambda: len(rig.fakes.moved_goals) > 1)
    assert rig.fakes.moved_goals[-1].pose.position.x == pytest.approx(2.3)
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
