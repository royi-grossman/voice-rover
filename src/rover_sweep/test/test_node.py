import pytest
import rclpy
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
