"""Keyword spotting for "stop", ahead of the recogniser.

The recogniser only starts once the speaker has finished and the silence after the sentence has
passed. A small streaming transducer (sherpa-onnx, 3.3 M parameters) listens to the same audio and
reports a stop word a fraction of a second after it is spoken. It can only add stops: the recogniser
path still runs and is not filtered by it.
"""

from __future__ import annotations

import tempfile
from pathlib import Path
from typing import Any

import numpy as np

from rover_voice.audio import SAMPLE_RATE, Samples

# BPE spelling of each keyword for the model's vocabulary.
KEYWORDS = {"stop": "▁ST O P", "halt": "▁HA L T", "freeze": "▁F RE E Z E"}
_BLOCK = 512
# The decoder looks ahead: without trailing silence a final word is never reported.
_TAIL = np.zeros(int(0.66 * SAMPLE_RATE), dtype=np.float32)


def _load_engine(model_dir: Path, boost: float, threshold: float) -> Any:
    import sherpa_onnx

    with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False, encoding="utf-8") as file:
        for word, tokens in KEYWORDS.items():
            file.write(f"{tokens} :{boost} #{threshold} @{word}\n")
    try:
        return sherpa_onnx.KeywordSpotter(
            tokens=str(model_dir / "tokens.txt"),
            encoder=str(model_dir / "encoder.onnx"),
            decoder=str(model_dir / "decoder.onnx"),
            joiner=str(model_dir / "joiner.onnx"),
            keywords_file=file.name,
            num_threads=1,
        )
    finally:
        Path(file.name).unlink()


class StopSpotter:
    def __init__(
        self,
        model_dir: str | Path | None = None,
        boost: float = 1.0,
        threshold: float = 0.1,
        engine: Any = None,
    ) -> None:
        self._engine = engine or _load_engine(Path(model_dir or ""), boost, threshold)
        self._stream = self._engine.create_stream()

    def push(self, samples: Samples) -> list[str]:
        """Feed 16 kHz audio and return the keywords completed in it."""
        heard: list[str] = []
        for start in range(0, samples.size, _BLOCK):
            self._stream.accept_waveform(SAMPLE_RATE, samples[start : start + _BLOCK])
            while self._engine.is_ready(self._stream):
                self._engine.decode_stream(self._stream)
                if word := self._engine.get_result(self._stream):
                    heard.append(word)
                    self._engine.reset_stream(self._stream)
        return heard

    def flush(self) -> list[str]:
        """End of a stream (push to talk released)."""
        heard = self.push(_TAIL)
        self._stream = self._engine.create_stream()
        return heard
