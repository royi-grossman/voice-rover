"""/voice/say -> Piper -> /voice/audio_out."""

from __future__ import annotations

from rclpy.node import Node
from std_msgs.msg import String

from rover_interfaces.msg import AudioChunk
from rover_voice import models
from rover_voice.german_answers import to_german
from rover_voice.nodes.common import AUDIO_QOS, Worker, audio_message, spin
from rover_voice.tts import Speaker


class TtsNode(Node):
    def __init__(self) -> None:
        super().__init__("tts_node")
        voice = self.declare_parameter("voice", models.DEFAULT_VOICE).value
        length_scale = self.declare_parameter("length_scale", 1.0).value
        self._speaker = Speaker(models.voice_path(voice), length_scale)
        self._german = None
        if self.declare_parameter("language", "en").value == "de":
            self._german = Speaker(models.voice_path(models.GERMAN_VOICE), length_scale)
            # What is said aloud, for the console's conversation.
            self._spoken = self.create_publisher(String, "/voice/spoken", 10)
        self._publisher = self.create_publisher(AudioChunk, "/voice/audio_out", AUDIO_QOS)
        self._worker: Worker[str] = Worker(self, self._say)
        self.create_subscription(String, "/voice/say", self._on_say, 10)
        self.get_logger().info(f"ready, voice {voice}")

    def _on_say(self, message: String) -> None:
        if message.data.strip():
            self._worker.put(message.data.strip())

    def _say(self, text: str) -> None:
        speaker = self._speaker
        if self._german:
            if translated := to_german(text):
                speaker, text = self._german, translated
                self._spoken.publish(String(data=text))
            else:
                self.get_logger().warning(f"no German for '{text}', said in English")
        rate = speaker.sample_rate
        # One sentence of look-ahead, so that the final chunk can be flagged.
        previous = None
        for block in speaker.stream(text):
            if previous is not None:
                self._publisher.publish(audio_message(self, previous, rate, last=False))
            previous = block
        if previous is not None:
            self._publisher.publish(audio_message(self, previous, rate, last=True))

    def destroy_node(self) -> None:
        self._worker.close()
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    spin(TtsNode, args)
