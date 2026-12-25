"""One command in, one command out, and silence when there is none."""

import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist, TwistStamped


@pytest.fixture
def node():
    rclpy.init()
    node = rclpy.create_node("test_command_stamper")
    binary = Path(get_package_prefix("rover_base")) / "lib/rover_base/command_stamper"
    process = subprocess.Popen([str(binary)])
    yield node
    process.terminate()
    process.wait(timeout=10)
    node.destroy_node()
    rclpy.shutdown()


def spin(node, seconds, until=lambda: False):
    deadline = time.monotonic() + seconds
    while not until() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    return until()


def test_every_command_is_passed_on_once(node):
    received = []
    publisher = node.create_publisher(Twist, "cmd_vel", 1)
    node.create_subscription(TwistStamped, "wheel_controller/cmd_vel", received.append, 10)
    assert spin(
        node,
        20,
        lambda: publisher.get_subscription_count()
        and node.count_publishers("wheel_controller/cmd_vel"),
    )
    spin(node, 0.5)
    command = Twist()
    command.linear.x, command.angular.z = 0.4, -0.7
    publisher.publish(command)
    assert spin(node, 10, lambda: received)
    spin(node, 1.0)
    assert len(received) == 1  # nothing is repeated: the controller's timeout has to work
    assert (received[0].twist.linear.x, received[0].twist.angular.z) == (0.4, -0.7)
    assert received[0].header.stamp.sec == received[0].header.stamp.nanosec == 0
