"""Speech to text on the CPU with sherpa-onnx.

A recogniser turns one utterance into text. ``create`` picks it by name, so the node and the
evaluation do not know which model they are using.
"""

from __future__ import annotations

import re
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import Any, Protocol

from rover_voice.audio import SAMPLE_RATE, Samples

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
# The order itself. Without it "go to area A" often came out as "good to area A", which is no order.
COMMAND_WORDS: tuple[str, ...] = ("go to",)
# Above about 3.5 the decoder starts to recite the hotwords instead of the sentence.
HOTWORD_SCORE = 2.5
# sherpa-onnx drops every hotword if one of them has a character the model cannot spell.
_SPELLABLE = re.compile(r"^[A-Za-z0-9' -]+$")


class Recogniser(Protocol):
    vocabulary: tuple[str, ...]
    """Names worth listening out for; ignored by models that cannot be biased."""

    def transcribe(self, samples: Samples) -> str:
        """Return what was said in an utterance of 16 kHz audio, or ""."""


def hotwords(vocabulary: Sequence[str]) -> str:
    """The vocabulary in sherpa-onnx's per-stream form, "one/two/three".

    The models write capitals and match hotwords case by case, so "area B" must also be listed as
    "Area B".
    """
    words: dict[str, None] = {}
    for word in vocabulary:
        if _SPELLABLE.match(word):
            words[word] = None
            words[word[0].upper() + word[1:]] = None
    return "/".join(words)


class SherpaRecogniser:
    def __init__(self, engine: Any, biased: bool, vocabulary: Sequence[str] = DOMAIN_WORDS) -> None:
        self.vocabulary = tuple(vocabulary)
        self._engine = engine
        self._biased = biased

    def transcribe(self, samples: Samples) -> str:
        words = hotwords((*COMMAND_WORDS, *self.vocabulary)) if self._biased else ""
        stream = (
            self._engine.create_stream(hotwords=words) if words else (self._engine.create_stream())
        )
        stream.accept_waveform(SAMPLE_RATE, samples)
        self._engine.decode_stream(stream)
        text = stream.result.text.strip()
        return text if any(char.isalnum() for char in text) else ""


def _parakeet(model: Path, threads: int, score: float) -> SherpaRecogniser:
    import sherpa_onnx

    engine = sherpa_onnx.OfflineRecognizer.from_transducer(
        encoder=str(model / "encoder.int8.onnx"),
        decoder=str(model / "decoder.int8.onnx"),
        joiner=str(model / "joiner.int8.onnx"),
        tokens=str(model / "tokens.txt"),
        num_threads=threads,
        model_type="nemo_transducer",
        # Only beam search takes hotwords.
        decoding_method="modified_beam_search" if score > 0 else "greedy_search",
        hotwords_score=score,
        modeling_unit="bpe",
        bpe_vocab=str(model / "bpe.vocab"),
    )
    return SherpaRecogniser(engine, biased=score > 0)


def _moonshine(model: Path, threads: int, score: float) -> SherpaRecogniser:
    import sherpa_onnx

    engine = sherpa_onnx.OfflineRecognizer.from_moonshine_v2(
        encoder=str(model / "encoder_model.ort"),
        decoder=str(model / "decoder_model_merged.ort"),
        tokens=str(model / "tokens.txt"),
        num_threads=threads,
    )
    return SherpaRecogniser(engine, biased=False)


def _parakeet_multilingual(model: Path, threads: int, score: float) -> SherpaRecogniser:
    # 25 languages, German among them. Without hotwords: they did not help short German commands.
    return _parakeet(model, threads, 0.0)


RECOGNISERS: dict[str, Callable[[Path, int, float], SherpaRecogniser]] = {
    "parakeet": _parakeet,
    "parakeet_v3": _parakeet_multilingual,
    # A fifth of the disk and half the memory, and clearly less accurate.
    "moonshine": _moonshine,
}
DEFAULT_RECOGNISER = "parakeet"
GERMAN_RECOGNISER = "parakeet_v3"


def create(
    name: str, model_dir: str | Path, threads: int = 2, hotword_score: float = HOTWORD_SCORE
) -> Recogniser:
    if name not in RECOGNISERS:
        raise ValueError(f"unknown recogniser '{name}', choose from {', '.join(RECOGNISERS)}")
    return RECOGNISERS[name](Path(model_dir), threads, hotword_score)
