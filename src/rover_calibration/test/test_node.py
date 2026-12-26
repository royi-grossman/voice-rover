"""A spoken "stop" ends the calibration drive."""

import pytest
import rclpy

from rover_calibration import node
from rover_interfaces.msg import VoiceCommand


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_stop_ends_the_drive(ros):
    calibrator = node.Calibrator()
    sent = []
    calibrator._wheels.publish = sent.append
    calibrator._on_command(VoiceCommand(action=VoiceCommand.STOP))
    with pytest.raises(node.Stuck, match="told to stop"):
        calibrator.spin_until(lambda: False, "never", 5.0, (0.25, 0.0))
    assert [(m.linear.x, m.angular.z) for m in sent] == [(0.0, 0.0)]
    calibrator.destroy_node()
