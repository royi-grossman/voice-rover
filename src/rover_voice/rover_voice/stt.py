"""Speech to text with faster-whisper on the CPU.

The recogniser is biased towards the robot's vocabulary. Bias makes Whisper more likely to invent a
command out of noise, so every segment is checked before it is accepted.
"""

from __future__ import annotations

from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol

from rover_voice.audio import Samples

DOMAIN_WORDS: tuple[str, ...] = (
    "area A",
    "area B",
    "area C",
    "area D",
    "charging station",
    "loading bay",
    "packing area",
    "office",
)


@dataclass(frozen=True)
class Transcript:
    text: str
    confidence: float
    """Duration-weighted mean token probability, 0..1."""


@dataclass(frozen=True)
class SttConfig:
    beam_size: int = 3
    cpu_threads: int = 2
    bias: str = "hotwords"
    """``hotwords``, ``prompt`` or ``none``."""
    max_no_speech_prob: float = 0.6
    min_avg_logprob: float = -1.0
    max_compression_ratio: float = 2.4
    max_echoed_words: int = 2
    """A segment naming more vocabulary entries than this is the bias list read back."""


class Segment(Protocol):
    text: str
    start: float
    end: float
    avg_logprob: float
    no_speech_prob: float
    compression_ratio: float


def filter_segments(
    segments: Iterable[Segment], config: SttConfig, vocabulary: Sequence[str] = ()
) -> Transcript:
    """Drop segments that look like hallucinations and join the rest."""
    texts: list[str] = []
    weighted, duration = 0.0, 0.0
    for segment in segments:
        text = segment.text.strip()
        if not any(char.isalnum() for char in text):
            continue
        unsure = segment.avg_logprob < config.min_avg_logprob
        if unsure and segment.no_speech_prob > config.max_no_speech_prob:
            continue
        # Far below the threshold is rejected whatever the no-speech estimate says.
        if segment.avg_logprob < config.min_avg_logprob - 0.3:
            continue
        if segment.compression_ratio > config.max_compression_ratio:
            continue
        lowered = text.lower()
        if sum(word.lower() in lowered for word in vocabulary) > config.max_echoed_words:
            continue
        texts.append(text)
        length = max(segment.end - segment.start, 0.1)
        weighted += segment.avg_logprob * length
        duration += length
    if not texts:
        return Transcript("", 0.0)
    return Transcript(" ".join(texts), min(1.0, 2.718281828 ** (weighted / duration)))


class Transcriber:
    def __init__(
        self,
        model_path: str | Path,
        config: SttConfig | None = None,
        vocabulary: Sequence[str] = DOMAIN_WORDS,
        model: Any = None,
    ) -> None:
        self.config = config or SttConfig()
        self.vocabulary = tuple(vocabulary)
        if model is None:
            from faster_whisper import WhisperModel

            model = WhisperModel(
                str(model_path),
                device="cpu",
                compute_type="int8",
                cpu_threads=self.config.cpu_threads,
                local_files_only=True,
            )
        self._model = model

    def _bias(self) -> dict[str, str]:
        words = ", ".join(self.vocabulary)
        if self.config.bias == "hotwords":
            return {"hotwords": words}
        if self.config.bias == "prompt":
            return {"initial_prompt": f"Commands to a warehouse robot. Places: {words}."}
        return {}

    def transcribe(self, samples: Samples) -> Transcript:
        segments, _ = self._model.transcribe(
            samples,
            language="en",
            beam_size=self.config.beam_size,
            temperature=0.0,
            condition_on_previous_text=False,
            without_timestamps=True,
            **self._bias(),
        )
        return filter_segments(segments, self.config, self.vocabulary)
