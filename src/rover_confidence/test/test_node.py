"""The node starts, and speaks when its mind changes."""

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from std_msgs.msg import Bool

from rover_confidence import node


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_it_starts_and_slows_down_when_in_doubt(ros):
    confidence = node.Confidence()
    limits, said = [], []
    confidence._limit.publish = limits.append
    confidence._say.publish = said.append
    for value in (0.5, 0.5, 0.5, 0.95, 0.95, 0.95):
        confidence.judge(value)
    assert [m.speed_limit for m in limits] == [node.SLOW, 0.0]
    assert [m.data for m in said][0].startswith("I'm not sure")
    assert "may still be wrong" in said[1].data
    confidence.destroy_node()


def test_found_again_on_the_old_map_ends_the_doubt(ros):
    confidence = node.Confidence()
    limits, said, reports = [], [], []
    confidence._limit.publish = limits.append
    confidence._say.publish = said.append
    confidence._diagnostics.publish = reports.append
    confidence._on_lost(Bool(data=False))  # said at the start: nothing to do
    confidence._on_lost(Bool(data=True))
    for value in (0.5, 0.5, 0.5):
        confidence.judge(value)
    assert [m.speed_limit for m in limits] == [node.SLOW]
    assert said == []  # the relocaliser speaks
    confidence._on_lost(Bool(data=False))
    assert [m.speed_limit for m in limits] == [node.SLOW, 0.0]
    confidence.judge(0.95)
    assert reports[-1].status[0].level == DiagnosticStatus.OK
    confidence.destroy_node()
