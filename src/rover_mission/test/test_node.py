"""The mission node against fake Nav2, explorer and place registry."""

import time

import pytest
import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String

from rover_interfaces.action import Explore, HandleBox
from rover_interfaces.msg import ArmState, MissionStatus, Place, PlaceArray, VoiceCommand
from rover_interfaces.srv import SavePlace
from rover_mission.node import LATCHED, MissionNode


class Fakes(Node):
    def __init__(self):
        super().__init__("fakes")
        group = ReentrantCallbackGroup()
        self.said, self.statuses = [], []
        self.navigations, self.cancelled, self.searches = [], [], []
        self.accepted = 0  # as in Nav2, a new navigation replaces the running one
        self.results = []  # what the next navigations do: "abort" or "succeed"; else they run on
        self.commands = self.create_publisher(VoiceCommand, "voice/command", 10)
        self.places = self.create_publisher(PlaceArray, "places", LATCHED)
        self.create_subscription(String, "voice/say", lambda m: self.said.append(m.data), 10)
        self.create_subscription(MissionStatus, "mission/status", self.statuses.append, 20)
        self.create_service(SavePlace, "places/save", self._save, callback_group=group)
        cancel = lambda _: CancelResponse.ACCEPT  # noqa: E731
        ActionServer(
            self, NavigateToPose, "navigate_to_pose", self._drive,
            cancel_callback=cancel, callback_group=group,
        )  # fmt: skip
        ActionServer(
            self, Explore, "explore", self._search, cancel_callback=cancel, callback_group=group
        )
        self.handled = []  # (task, item, x of the target)
        self.arm = self.create_publisher(ArmState, "arm/state", LATCHED)
        ActionServer(
            self,
            HandleBox,
            "arm/handle",
            self._handle,
            cancel_callback=cancel,
            callback_group=group,
        )

    def _handle(self, handle):
        goal = handle.request
        self.handled.append((goal.task, goal.item, goal.target.pose.position.x))
        holding = goal.item if goal.task == HandleBox.Goal.PICK else ""
        self.arm.publish(ArmState(stowed=True, holding=holding))
        time.sleep(0.2)
        handle.succeed()
        return HandleBox.Result()

    def _save(self, request, response):
        response.success = request.use_current_pose
        return response

    def _drive(self, handle):
        target = handle.request.pose.pose.position
        self.navigations.append((target.x, target.y))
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

    def command(self, action, place="", item=""):
        self.commands.publish(VoiceCommand(action=action, place=place, confidence=0.95, item=item))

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


def test_a_delivery_drives_picks_drives_and_places(rig):
    rig.fakes.results = ["succeed", "succeed"]
    rig.fakes.publish_places(("home", 0.0, 2), ("area A", 3.0, 0), ("pick-up table", 1.0, 0))
    rig.fakes.arm.publish(ArmState(stowed=True))
    rig.until(lambda: rig.mission._mission.has_arm and rig.mission._arm.server_is_ready())
    rig.fakes.command(VoiceCommand.DELIVER, "area A", "red box")
    rig.until(lambda: "The red box is at area A." in rig.fakes.said)
    assert rig.fakes.navigations == [(1.0, 0.0), (3.0, 0.0)]
    (picked, item, table), (placed, _, x) = rig.fakes.handled
    assert (picked, item, placed) == (HandleBox.Goal.PICK, "red box", HandleBox.Goal.PLACE)
    assert x == pytest.approx(3.58)  # in front of the robot when it stands at area A
    assert table == pytest.approx(1.8)


def test_the_arm_is_folded_before_driving(rig):
    rig.fakes.arm.publish(ArmState(stowed=False))
    rig.until(lambda: not rig.mission._stowed and rig.mission._arm.server_is_ready())
    rig.fakes.command(VoiceCommand.GO_TO, "area A")
    rig.until(lambda: rig.fakes.navigations == [(3.0, 0.0)])
    assert [task for task, _, _ in rig.fakes.handled] == [HandleBox.Goal.STOW]
