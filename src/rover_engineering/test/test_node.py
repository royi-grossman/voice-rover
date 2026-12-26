"""The relay with the messages Nav2 really sends."""

import pytest
import rclpy
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock
from visualization_msgs.msg import Marker, MarkerArray

from rover_engineering.node import FRESH, EngineeringNode


@pytest.fixture
def node():
    rclpy.init()
    node = EngineeringNode()
    node.sent = []
    node._view = type("Publisher", (), {"publish": lambda _, view: node.sent.append(view)})()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def markers(motions: int, points: int) -> bytes:
    """As MPPI fills them: one sphere for every point, and no time stamp."""
    message = MarkerArray()
    for name, count in (("Candidate Trajectories", motions * points), ("Optimal Trajectory", 40)):
        for i in range(count):
            marker = Marker(ns=name, id=i, type=Marker.SPHERE)
            marker.header.frame_id = "odom"
            marker.pose.position.x = i * 0.1
            message.markers.append(marker)
    return serialize_message(message)


def clock(seconds: float) -> Clock:
    message = Clock()
    message.clock.sec, message.clock.nanosec = int(seconds), int(seconds % 1 * 1e9)
    return message


def test_the_motions_are_shown_while_they_are_fresh(node):
    node._on_clock(clock(80.0))
    node._on_markers(markers(80, 10))
    node._publish()
    view = node.sent[-1]
    assert (view.points, len(view.candidates), len(view.chosen)) == (10, 80 * 10 * 2, 40 * 2)
    assert view.header.frame_id == "odom"
    node._on_clock(clock(80.0 + FRESH + 0.1))  # the controller has stopped
    node._publish()
    assert not node.sent[-1].candidates and not node.sent[-1].chosen
