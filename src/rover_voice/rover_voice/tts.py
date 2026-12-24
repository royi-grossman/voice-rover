"""Text to speech with Piper."""

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path

import numpy as np

from rover_voice.audio import Pcm


class Speaker:
    def __init__(self, voice_path: str | Path, length_scale: float = 1.0) -> None:
        from piper_tts import PiperVoice

        self._voice = PiperVoice.load(voice_path)
        self._length_scale = length_scale

    @property
    def sample_rate(self) -> int:
        return int(self._voice.config.sample_rate)

    def stream(self, text: str, speaker_id: int | None = None) -> Iterator[Pcm]:
        """Yield one block of PCM per sentence."""
        from piper_tts import SynthesisConfig

        config = SynthesisConfig(speaker_id=speaker_id, length_scale=self._length_scale)
        for chunk in self._voice.synthesize(text, syn_config=config):
            yield np.frombuffer(chunk.audio_int16_bytes, dtype=np.int16)

    def synthesize(self, text: str, speaker_id: int | None = None) -> Pcm:
        blocks = list(self.stream(text, speaker_id))
        return np.concatenate(blocks) if blocks else np.empty(0, dtype=np.int16)
