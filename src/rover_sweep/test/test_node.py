from types import SimpleNamespace

import pytest
import rclpy
from rclpy.task import Future
from std_msgs.msg import Bool

from rover_interfaces.msg import VoiceCommand
from rover_sweep.node import SweepNode


def test_the_node_starts_and_answers_without_a_map():
    rclpy.init()
    try:
        node = SweepNode()
        said = []
        node.say = said.append
        node.on_command(VoiceCommand(action=VoiceCommand.SWEEP, place="area B"))
        assert said == ["I don't know where area B is yet. Ask me to explore first."]
        node.destroy_node()
    finally:
        rclpy.try_shutdown()


@pytest.mark.parametrize("trouble", ["on_blind", "on_lost"])
def test_no_sweep_while_blind_or_lost(trouble):
    rclpy.init()
    try:
        node = SweepNode()
        said = []
        node.say = said.append
        getattr(node, trouble)(Bool(data=True))
        node.on_command(VoiceCommand(action=VoiceCommand.SWEEP, place="area B"))
        assert said == [] and node.area is None
        node.destroy_node()
    finally:
        rclpy.try_shutdown()


class Nav:
    """Accepts every goal, and reports on it only when told."""

    def __init__(self):
        self.goals, self.reports, self.cancelled = [], [], 0

    def server_is_ready(self):
        return True

    def cancel_goal_async(self):
        self.cancelled += 1

    def send_goal_async(self, goal, feedback_callback):
        self.goals.append(goal)
        self.reports.append(feedback_callback)
        answer = Future()
        answer.set_result(
            SimpleNamespace(
                accepted=True, cancel_goal_async=self.cancel_goal_async, get_result_async=Future
            )
        )
        return answer


@pytest.fixture
def sweeping():
    rclpy.init()
    node = SweepNode()
    node.nav = node.follow = nav = Nav()
    node.clock = 10.0
    node.now = lambda: node.clock
    node.goals = [(False, (0.0, 0.0), (1.0, 0.0)), (True, (0.0, 0.0), (1.0, 0.0))]
    node.next_goal()
    yield node, nav
    node.destroy_node()
    rclpy.try_shutdown()


def test_a_goal_nav2_never_began_is_sent_again_twice(sweeping):
    node, nav = sweeping
    for sent in (1, 2, 3):
        assert len(nav.goals) == sent and nav.cancelled == sent - 1
        node.clock += 4.0
        node.look_for_lost_goal()
        assert len(nav.goals) == sent
        node.clock += 2.0
        node.look_for_lost_goal()
    assert len(nav.goals) == 3 and nav.cancelled == 3
    assert node.failed == 1 and node.goal_handle is None and node.number % 2 == 0
    assert len(node.goals) == 1, "the lane is still to be driven"


def test_a_goal_it_drives_to_is_left_alone(sweeping):
    node, nav = sweeping
    nav.reports[0](None)
    node.clock += 60.0
    node.look_for_lost_goal()
    assert len(nav.goals) == 1 and not nav.cancelled
