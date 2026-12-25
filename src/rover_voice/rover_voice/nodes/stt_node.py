"""/voice/audio_in -> voice activity detection -> Whisper -> /voice/transcript."""

from __future__ import annotations

import time

from rclpy.node import Node
from std_msgs.msg import String

from rover_interfaces.msg import AudioChunk, PlaceArray, VoiceCommand
from rover_voice import models
from rover_voice.audio import Samples, resample, to_float
from rover_voice.nodes.common import AUDIO_QOS, LATCHED_QOS, Worker, message_pcm, spin
from rover_voice.stopgate import GatedSegmenter
from rover_voice.stt import DOMAIN_WORDS, SttConfig, Transcriber
from rover_voice.vad import SileroVad, UtteranceSegmenter, VadConfig


class SttNode(Node):
    def __init__(self) -> None:
        super().__init__("stt_node")
        model = self.declare_parameter("whisper_model", models.DEFAULT_WHISPER_MODEL).value
        config = SttConfig(
            beam_size=self.declare_parameter("beam_size", SttConfig.beam_size).value,
            cpu_threads=self.declare_parameter("cpu_threads", SttConfig.cpu_threads).value,
            bias=self.declare_parameter("bias", SttConfig.bias).value,
        )
        vad = VadConfig(
            start_threshold=self.declare_parameter(
                "vad_threshold", VadConfig.start_threshold
            ).value,
            min_silence_s=self.declare_parameter("min_silence", VadConfig.min_silence_s).value,
        )
        self._idle_timeout = self.declare_parameter("idle_timeout", 1.0).value
        self._transcriber = Transcriber(models.whisper_model_path(model), config)
        self._segmenter = GatedSegmenter(
            UtteranceSegmenter(SileroVad(models.vad_model_path()), vad)
        )
        self._last_audio: float | None = None
        self._publisher = self.create_publisher(String, "/voice/transcript", 10)
        self._worker: Worker[tuple[int, Samples]] = Worker(self, self._transcribe)
        self.create_subscription(AudioChunk, "/voice/audio_in", self._on_audio, AUDIO_QOS)
        self.create_subscription(PlaceArray, "/places", self._on_places, LATCHED_QOS)
        self.create_subscription(VoiceCommand, "/voice/command", self._on_command, 10)
        self.create_timer(0.2, self._on_timer)
        self.get_logger().info(f"ready, Whisper {model} int8")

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
        """Close the utterance if the stream stopped without saying so."""
        if self._last_audio and time.monotonic() - self._last_audio > self._idle_timeout:
            self._submit(self._segmenter.flush())
            self._last_audio = None

    def _on_places(self, message: PlaceArray) -> None:
        names = [place.name for place in message.places]
        known = {word.lower() for word in DOMAIN_WORDS}
        extra = [name for name in names if name.lower() not in known]
        self._transcriber.vocabulary = (*DOMAIN_WORDS, *extra)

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
        transcript = self._transcriber.transcribe(utterance)
        if not transcript.text or not self._segmenter.current(tag):
            return
        self.get_logger().info(
            f"heard '{transcript.text}' ({time.monotonic() - started:.2f} s, "
            f"confidence {transcript.confidence:.2f})"
        )
        self._publisher.publish(String(data=transcript.text))

    def destroy_node(self) -> None:
        self._worker.close()
        super().destroy_node()


def main(args: list[str] | None = None) -> None:
    spin(SttNode, args)
