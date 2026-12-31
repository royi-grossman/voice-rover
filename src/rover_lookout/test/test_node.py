"""The node starts, and reads the stamp of a message without decoding it."""

import pytest
import rclpy
from builtin_interfaces.msg import Time
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CompressedImage

from rover_interfaces.msg import ArmState
from rover_lookout import node


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_it_starts(ros):
    node.Lookout().destroy_node()


def test_stamps_and_the_nearest_message():
    raws = []
    for sec in (3, 4):
        msg = CompressedImage()
        msg.header.stamp = Time(sec=sec, nanosec=500_000_000)
        raws.append(serialize_message(msg))
    assert node.stamp_of(raws[1]) == pytest.approx(4.5)
    assert node.nearest(raws, 3.45) == raws[0]
    assert node.nearest(raws, 9.0) is None


def test_a_box_it_has_put_down_itself_is_no_news(ros):
    lookout = node.Lookout()
    lookout._at = (2.0, 1.0)
    lookout._on_arm(ArmState(holding="red box"))
    assert not lookout._mine((2.8, 1.0))
    lookout._on_arm(ArmState())
    lookout._at = (6.0, 1.0)
    assert not lookout._mine((5.0, 1.0)), "too far from where it was put"
    assert lookout._mine((2.8, 1.0))
    assert not lookout._mine((2.8, 1.0)), "one box explains one thing"
    lookout._at = (2.0, 1.0)
    for later, mine in ((lookout.EXCUSED - 0.1, True), (lookout.EXCUSED + 0.1, False)):
        lookout._on_arm(ArmState(holding="blue box"))
        lookout._on_arm(ArmState())
        lookout._now += later
        assert lookout._mine((2.8, 1.0)) is mine
    lookout.destroy_node()
