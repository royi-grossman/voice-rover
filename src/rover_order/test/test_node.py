"""The node starts, leaves a low-confidence order to the mission and forwards an unknown one."""

import pytest
import rclpy

from rover_interfaces.msg import VoiceCommand
from rover_order import node


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def test_an_order_it_cannot_work_out_goes_on_as_spoken(ros):
    order = node.Order()
    sent = []
    order._commands.publish = sent.append
    asked = VoiceCommand(
        action=VoiceCommand.GO_TO, item=node.BEST, confidence=0.9, stops=["x", "y"], place="x"
    )
    order._on_command(asked)
    [again] = sent
    assert (again.item, list(again.stops), again.place) == ("", ["x", "y"], "x")
    asked.confidence = 0.3
    order._on_command(asked)
    assert len(sent) == 1
    order.destroy_node()
