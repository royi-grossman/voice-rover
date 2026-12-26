"""The node starts, and speaks when its mind changes."""

import pytest
import rclpy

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
