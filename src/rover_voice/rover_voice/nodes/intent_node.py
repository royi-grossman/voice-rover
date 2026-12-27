"""/voice/transcript and /voice/text_in -> /voice/command."""

from __future__ import annotations

from rclpy.node import Node
from std_msgs.msg import String

from rover_interfaces.msg import PlaceArray, VoiceCommand
from rover_voice.german import NOT_UNDERSTOOD, to_english
from rover_voice.intent import DEFAULT_THRESHOLD, SIGN_NAMES, parse
from rover_voice.nodes.common import LATCHED_QOS, spin
from rover_voice.stopgate import StopGuard


class IntentNode(Node):
    def __init__(self) -> None:
        super().__init__("intent_node")
        self._threshold = self.declare_parameter("threshold", DEFAULT_THRESHOLD).value
        # Names that may be on a sign the robot has not passed yet; saved places come on /places.
        self._vocabulary = tuple(self.declare_parameter("vocabulary", list(SIGN_NAMES)).value)
        self._german = self.declare_parameter("language", "en").value == "de"
        self._places: tuple[str, ...] = ()
        self._goods: tuple[str, ...] = ()  # things the inventory has seen: destinations too
        self._guard = StopGuard()
        self._publisher = self.create_publisher(VoiceCommand, "voice/command", 10)
        self.create_subscription(PlaceArray, "places", self._on_places, LATCHED_QOS)
        self.create_subscription(PlaceArray, "inventory/goods", self._on_goods, LATCHED_QOS)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10)
        self.create_subscription(String, "voice/transcript", self._on_heard, 10)
        self.create_subscription(String, "voice/text_in", self._on_text, 10)

    def _on_places(self, message: PlaceArray) -> None:
        self._places = tuple(place.name for place in message.places)

    def _on_goods(self, message: PlaceArray) -> None:
        self._goods = tuple(place.name for place in message.places)

    def _on_command(self, message: VoiceCommand) -> None:
        if message.action == VoiceCommand.STOP:
            self._guard.stop()

    def _on_heard(self, message: String) -> None:
        self._on_text(message, spoken=True)

    def _on_text(self, message: String, spoken: bool = False) -> None:
        text = message.data.strip()
        if not text:
            return
        english = to_english(text) if self._german else text
        # Typed text may also be English: the schedule gives its orders back that way.
        if english == NOT_UNDERSTOOD and not spoken:
            english = text
        intent = parse(
            english, (*self._places, *self._goods), self._threshold, vocabulary=self._vocabulary
        )
        if spoken and self._guard.blocks(intent.action):
            self.get_logger().info(f"'{text}' was said before the stop: ignored")
            return
        command = VoiceCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.transcript = text
        command.action = int(intent.action)
        command.place = intent.place
        command.item = intent.item
        command.confidence = float(intent.confidence)
        command.stops = list(intent.stops)
        self._publisher.publish(command)
        words = [intent.action.name, intent.item, ", ".join(intent.stops) or intent.place]
        self.get_logger().info(f"'{text}' -> {' '.join(filter(None, words))}")


def main(args: list[str] | None = None) -> None:
    spin(IntentNode, args)
