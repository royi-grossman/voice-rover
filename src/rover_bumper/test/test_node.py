"""The node starts, and says stop once when the lidar's picture stands still while driving."""

import pytest
import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

from rover_bumper import node


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_pushing_gives_one_stop(ros, monkeypatch):
    now = [0.0]
    monkeypatch.setattr(node.time, "monotonic", lambda: now[0])
    bumper = node.Bumper()
    stops = []
    bumper._commands.publish = stops.append
    wheels = Twist()
    wheels.linear.x = 0.4
    for step in range(60):
        now[0] = step * 0.05
        bumper._on_wheels(wheels)
        if step % 2 == 0:
            bumper._on_scan(LaserScan(ranges=[2.0] * 360))
    assert [m.transcript for m in stops] == [node.MINE]
    bumper.destroy_node()
