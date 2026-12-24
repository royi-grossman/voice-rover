"""/voice/transcript and /voice/text_in -> /voice/command."""

from __future__ import annotations

from rclpy.node import Node
from std_msgs.msg import String

from rover_interfaces.msg import PlaceArray, VoiceCommand
from rover_voice.intent import DEFAULT_THRESHOLD, parse
from rover_voice.nodes.common import LATCHED_QOS, spin


class IntentNode(Node):
    def __init__(self) -> None:
        super().__init__("intent_node")
        self._threshold = self.declare_parameter("threshold", DEFAULT_THRESHOLD).value
        self._places: tuple[str, ...] = ()
        self._publisher = self.create_publisher(VoiceCommand, "/voice/command", 10)
        self.create_subscription(PlaceArray, "/places", self._on_places, LATCHED_QOS)
        for topic in ("/voice/transcript", "/voice/text_in"):
            self.create_subscription(String, topic, self._on_text, 10)

    def _on_places(self, message: PlaceArray) -> None:
        self._places = tuple(place.name for place in message.places)

    def _on_text(self, message: String) -> None:
        text = message.data.strip()
        if not text:
            return
        intent = parse(text, self._places, self._threshold)
        command = VoiceCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.transcript = text
        command.action = int(intent.action)
        command.place = intent.place
        command.confidence = float(intent.confidence)
        self._publisher.publish(command)
        self.get_logger().info(f"'{text}' -> {intent.action.name} {intent.place}".rstrip())


def main(args: list[str] | None = None) -> None:
    spin(IntentNode, args)
