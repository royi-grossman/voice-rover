"""The node starts, and reads the stamp of a message without decoding it."""

import pytest
import rclpy
from builtin_interfaces.msg import Time
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CompressedImage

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
