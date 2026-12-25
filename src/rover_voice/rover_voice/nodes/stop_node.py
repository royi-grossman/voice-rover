"""/voice/audio_in -> keyword spotter -> STOP on /voice/command, without waiting for the recogniser.

It runs in its own process so that a transcription in progress cannot delay a stop.
"""

from __future__ import annotations

import time

from rclpy.node import Node

from rover_interfaces.msg import AudioChunk, VoiceCommand
from rover_voice import models
from rover_voice.audio import resample, to_float
from rover_voice.nodes.common import AUDIO_QOS, SPOTTER_TRANSCRIPT, message_pcm, spin
from rover_voice.spotter import StopSpotter


class StopNode(Node):
    def __init__(self) -> None:
        super().__init__("stop_node")
        self._spotter = StopSpotter(
            models.kws_model_dir(),
            boost=self.declare_parameter("boost", 1.0).value,
            threshold=self.declare_parameter("keyword_threshold", 0.1).value,
        )
        self._idle_timeout = self.declare_parameter("idle_timeout", 1.0).value
        self._last_audio: float | None = None
        self._publisher = self.create_publisher(VoiceCommand, "/voice/command", 10)
        self.create_subscription(AudioChunk, "/voice/audio_in", self._on_audio, AUDIO_QOS)
        self.create_timer(0.2, self._on_timer)
        self.get_logger().info("ready")

    def _on_audio(self, message: AudioChunk) -> None:
        if message.sample_rate == 0:
            return
        samples = resample(to_float(message_pcm(message)), message.sample_rate)
        heard = self._spotter.push(samples)
        self._last_audio = time.monotonic()
        if message.last:
            heard += self._spotter.flush()
            self._last_audio = None
        self._stop(heard)

    def _on_timer(self) -> None:
        if self._last_audio and time.monotonic() - self._last_audio > self._idle_timeout:
            self._last_audio = None
            self._stop(self._spotter.flush())

    def _stop(self, heard: list[str]) -> None:
        if not heard:
            return
        command = VoiceCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.transcript = SPOTTER_TRANSCRIPT
        command.action = VoiceCommand.STOP
        command.confidence = 1.0
        self._publisher.publish(command)
        self.get_logger().info(f"heard '{heard[0]}': STOP")


def main(args: list[str] | None = None) -> None:
    spin(StopNode, args)
