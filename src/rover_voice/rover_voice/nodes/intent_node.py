"""/voice/transcript and /voice/text_in -> /voice/command."""

from __future__ import annotations

import time

from rclpy.node import Node
from std_msgs.msg import String

from rover_interfaces.msg import PlaceArray, VoiceCommand
from rover_voice.intent import DEFAULT_THRESHOLD, SIGN_NAMES, Action, parse
from rover_voice.nodes.common import LATCHED_QOS, SPOTTER_TRANSCRIPT, spin


class IntentNode(Node):
    def __init__(self) -> None:
        super().__init__("intent_node")
        self._threshold = self.declare_parameter("threshold", DEFAULT_THRESHOLD).value
        # Names that may be on a sign the robot has not passed yet; saved places come on /places.
        self._vocabulary = tuple(self.declare_parameter("vocabulary", list(SIGN_NAMES)).value)
        self._places: tuple[str, ...] = ()
        # A STOP from the keyword spotter covers the one Whisper will report for the same words.
        self._stop_window = self.declare_parameter("stop_window", 4.0).value
        self._spotted = float("-inf")
        self._publisher = self.create_publisher(VoiceCommand, "/voice/command", 10)
        self.create_subscription(PlaceArray, "/places", self._on_places, LATCHED_QOS)
        self.create_subscription(VoiceCommand, "/voice/command", self._on_command, 10)
        self.create_subscription(String, "/voice/transcript", self._on_text, 10)
        self.create_subscription(String, "/voice/text_in", self._on_typed, 10)

    def _on_places(self, message: PlaceArray) -> None:
        self._places = tuple(place.name for place in message.places)

    def _on_command(self, message: VoiceCommand) -> None:
        if message.transcript == SPOTTER_TRANSCRIPT:
            self._spotted = time.monotonic()

    def _on_typed(self, message: String) -> None:
        self._spotted = float("-inf")  # typed text never repeats something spoken
        self._on_text(message)

    def _on_text(self, message: String) -> None:
        text = message.data.strip()
        if not text:
            return
        intent = parse(text, self._places, self._threshold, vocabulary=self._vocabulary)
        if intent.action is Action.STOP and time.monotonic() - self._spotted < self._stop_window:
            self._spotted = float("-inf")
            return
        self._spotted = float("-inf")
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
