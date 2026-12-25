"""Speech to text with faster-whisper on the CPU.

The recogniser is biased towards the robot's vocabulary. Bias makes Whisper more likely to invent a
command out of noise, so every segment is checked before it is accepted.
"""

from __future__ import annotations

import re
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol

import numpy as np

from rover_voice.audio import Samples
from rover_voice.intent import parse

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
    beam_size: int = 5
    cpu_threads: int = 2
    bias: str = "hotwords"
    """``hotwords``, ``prompt`` or ``none``."""
    max_no_speech_prob: float = 0.6
    min_avg_logprob: float = -1.0
    max_compression_ratio: float = 2.4
    area_margin: float = 0.5
    """Ask if another area letter scores within this of the chosen one (0 disables the check)."""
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


_LETTERED = re.compile(r"^area [a-d]$", re.IGNORECASE)


def _lettered(text: str) -> str:
    """The lettered area a transcript sends the robot to, or ""."""
    place = parse(text).place
    return f"area {place[-1].upper()}" if _LETTERED.match(place) else ""


def rival_area(text: str, hypotheses: Sequence[tuple[str, float]], margin: float) -> str:
    """Another area the audio could just as well have named, or "".

    ``hypotheses`` are the decoder's n-best ``(text, score)``; higher scores are better.
    """
    chosen = _lettered(text)
    if not chosen:
        return ""
    best: dict[str, float] = {}
    for hypothesis, score in hypotheses:
        if area := _lettered(hypothesis):
            best[area] = max(score, best.get(area, score))
    # An area the speaker also said ("not area A, area C") is not a rival reading.
    said = text.lower()
    rivals = {a: score for a, score in best.items() if a != chosen and a.lower() not in said}
    if not rivals or chosen not in best:
        return ""
    rival = max(rivals, key=rivals.__getitem__)
    return rival if best[chosen] - rivals[rival] < margin else ""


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
        result = filter_segments(segments, self.config, self.vocabulary)
        if self.config.area_margin > 0 and _lettered(result.text):
            hypotheses = self.hypotheses(samples)
            if rival := rival_area(result.text, hypotheses, self.config.area_margin):
                # The parser turns "area B or area D" into a question.
                text = f"{result.text.rstrip(' .!?')} or {rival}"
                return Transcript(text, result.confidence)
        return result

    def hypotheses(self, samples: Samples, count: int = 8) -> list[tuple[str, float]]:
        """N-best decodings, which faster-whisper's own interface does not expose."""
        model = self._model
        if not hasattr(model, "feature_extractor"):
            return []
        from faster_whisper.tokenizer import Tokenizer

        tokenizer = Tokenizer(model.hf_tokenizer, model.model.is_multilingual)
        features = model.feature_extractor(samples)[..., :3000]
        features = np.pad(features, ((0, 0), (0, 3000 - features.shape[-1])))
        hotwords = tokenizer.encode(" " + ", ".join(self.vocabulary))
        prompt = [tokenizer.sot_prev, *hotwords, *tokenizer.sot_sequence, tokenizer.no_timestamps]
        result = model.model.generate(
            model.encode(features),
            [prompt],
            beam_size=count,
            num_hypotheses=count,
            return_scores=True,
        )[0]
        return [
            (tokenizer.decode(ids), score)
            for ids, score in zip(result.sequences_ids, result.scores, strict=True)
        ]
