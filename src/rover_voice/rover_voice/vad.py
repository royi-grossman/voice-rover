"""Voice activity detection: cut an audio stream into utterances.

``UtteranceSegmenter`` holds the streaming logic and takes any frame scorer, so it is testable
without a model. ``SileroVad`` is the scorer used in production (Silero VAD through ONNX Runtime).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

import numpy as np

from rover_voice.audio import SAMPLE_RATE, Samples

FRAME_SAMPLES = 512
_CONTEXT_SAMPLES = 64


class FrameScorer(Protocol):
    def __call__(self, frame: Samples) -> float:
        """Return the probability that a ``FRAME_SAMPLES`` long frame contains speech."""

    def reset(self) -> None:
        """Forget the history of the stream."""


class SileroVad:
    """Silero VAD v5/v6 ONNX model for 16 kHz audio."""

    def __init__(self, model_path: str | Path) -> None:
        import onnxruntime

        options = onnxruntime.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self._session = onnxruntime.InferenceSession(
            str(model_path), sess_options=options, providers=["CPUExecutionProvider"]
        )
        self.reset()

    def reset(self) -> None:
        self._state = np.zeros((2, 1, 128), dtype=np.float32)
        self._context = np.zeros(_CONTEXT_SAMPLES, dtype=np.float32)

    def __call__(self, frame: Samples) -> float:
        window = np.concatenate([self._context, frame]).astype(np.float32)
        probability, self._state = self._session.run(
            None,
            {
                "input": window[None, :],
                "state": self._state,
                "sr": np.array(SAMPLE_RATE, dtype=np.int64),
            },
        )
        self._context = window[-_CONTEXT_SAMPLES:]
        return float(probability[0, 0])


@dataclass(frozen=True)
class VadConfig:
    start_threshold: float = 0.5
    end_threshold: float = 0.35
    min_speech_s: float = 0.15
    min_silence_s: float = 0.6
    pre_roll_s: float = 0.3
    max_utterance_s: float = 12.0


class UtteranceSegmenter:
    """Feed arbitrary-sized blocks of 16 kHz audio, get complete utterances back."""

    def __init__(self, scorer: FrameScorer, config: VadConfig | None = None) -> None:
        self._scorer = scorer
        self._config = config or VadConfig()
        frame_s = FRAME_SAMPLES / SAMPLE_RATE
        self._min_speech = max(1, round(self._config.min_speech_s / frame_s))
        self._min_silence = max(1, round(self._config.min_silence_s / frame_s))
        self._max_frames = max(1, round(self._config.max_utterance_s / frame_s))
        self._pre_roll: deque[Samples] = deque(maxlen=round(self._config.pre_roll_s / frame_s))
        self._pending = np.empty(0, dtype=np.float32)
        self._frames: list[Samples] = []
        self._speech = 0
        self._silence = 0

    @property
    def active(self) -> bool:
        """True while an utterance is being collected."""
        return bool(self._frames)

    def push(self, samples: Samples) -> list[Samples]:
        self._pending = np.concatenate([self._pending, samples.astype(np.float32)])
        done: list[Samples] = []
        offset = 0
        while self._pending.size - offset >= FRAME_SAMPLES:
            utterance = self._step(self._pending[offset : offset + FRAME_SAMPLES])
            offset += FRAME_SAMPLES
            if utterance is not None:
                done.append(utterance)
        self._pending = self._pending[offset:]
        return done

    def flush(self) -> list[Samples]:
        """End the stream (push to talk released): emit what is in progress and reset."""
        done: list[Samples] = []
        if self._pending.size:
            done = self.push(np.zeros(FRAME_SAMPLES - self._pending.size, dtype=np.float32))
        last = self._finish()
        if last is not None:
            done.append(last)
        self._pre_roll.clear()
        self._pending = np.empty(0, dtype=np.float32)
        self._scorer.reset()
        return done

    def _step(self, frame: Samples) -> Samples | None:
        probability = self._scorer(frame)
        if not self._frames:
            if probability < self._config.start_threshold:
                self._pre_roll.append(frame)
                return None
            self._frames = [*self._pre_roll, frame]
            self._pre_roll.clear()
            self._speech, self._silence = 1, 0
            return None

        self._frames.append(frame)
        if probability >= self._config.end_threshold:
            self._speech += 1
            self._silence = 0
        else:
            self._silence += 1
        if self._silence >= self._min_silence or len(self._frames) >= self._max_frames:
            return self._finish()
        return None

    def _finish(self) -> Samples | None:
        frames, speech = self._frames, self._speech
        self._frames, self._speech, self._silence = [], 0, 0
        if not frames or speech < self._min_speech:
            return None
        return np.concatenate(frames)
