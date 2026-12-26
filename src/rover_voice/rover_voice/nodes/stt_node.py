"""/voice/audio_in -> voice activity detection -> speech recogniser -> /voice/transcript."""

from __future__ import annotations

import time

from rclpy.node import Node
from std_msgs.msg import String

from rover_interfaces.msg import AudioChunk, PlaceArray, VoiceCommand
from rover_voice import models, stt
from rover_voice.audio import Samples, resample, to_float
from rover_voice.nodes.common import AUDIO_QOS, LATCHED_QOS, Worker, message_pcm, spin
from rover_voice.stopgate import GatedSegmenter
from rover_voice.vad import SileroVad, UtteranceSegmenter, VadConfig


class SttNode(Node):
    def __init__(self) -> None:
        super().__init__("stt_node")
        german = self.declare_parameter("language", "en").value == "de"
        name = self.declare_parameter("recogniser", "").value
        name = name or (stt.GERMAN_RECOGNISER if german else stt.DEFAULT_RECOGNISER)
        threads = self.declare_parameter("cpu_threads", 2).value
        score = self.declare_parameter("hotword_score", stt.HOTWORD_SCORE).value
        vad = VadConfig(
            start_threshold=self.declare_parameter(
                "vad_threshold", VadConfig.start_threshold
            ).value,
            min_silence_s=self.declare_parameter("min_silence", VadConfig.min_silence_s).value,
        )
        # More to listen out for, such as the names of several robots.
        words = self.declare_parameter("extra_words", [""]).value
        self._extra_words = tuple(word for word in words if word)
        self._idle_timeout = self.declare_parameter("idle_timeout", 1.0).value
        self._recogniser = stt.create(name, models.recogniser_dir(name), threads, score)
        self._segmenter = GatedSegmenter(
            UtteranceSegmenter(SileroVad(models.vad_model_path()), vad)
        )
        self._last_audio: float | None = None
        self._publisher = self.create_publisher(String, "voice/transcript", 10)
        self._worker: Worker[tuple[int, Samples]] = Worker(self, self._transcribe)
        self.create_subscription(AudioChunk, "voice/audio_in", self._on_audio, AUDIO_QOS)
        self.create_subscription(PlaceArray, "places", self._on_places, LATCHED_QOS)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10)
        self.create_timer(0.2, self._on_timer)
        self.get_logger().info(f"ready, {name}")

    def _on_audio(self, message: AudioChunk) -> None:
        if message.sample_rate == 0:
            self.get_logger().warning("dropped audio chunk with sample_rate 0")
            return
        samples = resample(to_float(message_pcm(message)), message.sample_rate)
        self._submit(self._segmenter.push(samples))
        if message.last:
            self._submit(self._segmenter.flush())
            self._last_audio = None
        else:
            self._last_audio = time.monotonic()

    def _on_timer(self) -> None:
        """Discard the utterance if the stream broke off: half a sentence must not be acted on."""
        if self._last_audio and time.monotonic() - self._last_audio > self._idle_timeout:
            self._segmenter.flush()
            self._last_audio = None

    def _on_places(self, message: PlaceArray) -> None:
        names = [place.name for place in message.places]
        known = {word.lower() for word in stt.DOMAIN_WORDS}
        extra = [name for name in names if name.lower() not in known]
        self._recogniser.vocabulary = (*stt.DOMAIN_WORDS, *self._extra_words, *extra)

    def _on_command(self, message: VoiceCommand) -> None:
        if message.action == VoiceCommand.STOP:
            self._segmenter.stop()

    def _submit(self, utterances: list[tuple[int, Samples]]) -> None:
        for utterance in utterances:
            self._worker.put(utterance)

    def _transcribe(self, item: tuple[int, Samples]) -> None:
        tag, utterance = item
        if not self._segmenter.current(tag):
            return  # begun before a stop
        started = time.monotonic()
        text = self._recogniser.transcribe(utterance)
        if not text or not self._segmenter.current(tag):
            return
        self.get_logger().info(f"heard '{text}' ({time.monotonic() - started:.2f} s)")
        self._publisher.publish(String(data=text))

    def destroy_node(self) -> None:
        self._worker.close()
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    spin(SttNode, args)
