"""Nothing heard before a stop may move the robot after it.

The stop spotter is faster than speech recognition, so an older sentence such as "go to area A" can
still be waiting for the recogniser, or be inside it, when the robot has already been told to stop.
"""

from __future__ import annotations

import time
from collections.abc import Callable

from rover_voice.audio import Samples
from rover_voice.intent import MOTION, Action
from rover_voice.vad import UtteranceSegmenter

# A transcript this close after a STOP was already on its way: no new sentence can be spoken,
# closed by silence and recognised so quickly.
IN_FLIGHT_S = 0.3


class GatedSegmenter:
    """An ``UtteranceSegmenter`` that tags each utterance with the stops it was begun before."""

    def __init__(self, segmenter: UtteranceSegmenter) -> None:
        self._segmenter = segmenter
        self._stops = 0
        self._open = 0
        """Stops heard before the utterance in progress began."""

    def push(self, samples: Samples) -> list[tuple[int, Samples]]:
        return self._tagged(lambda: self._segmenter.push(samples))

    def flush(self) -> list[tuple[int, Samples]]:
        return self._tagged(self._segmenter.flush)

    def stop(self) -> None:
        self._stops += 1

    def current(self, tag: int) -> bool:
        """False if a stop was heard since the utterance with this tag began."""
        return tag == self._stops

    def _tagged(self, step: Callable[[], list[Samples]]) -> list[tuple[int, Samples]]:
        began = self._open if self._segmenter.active else self._stops
        done = step()
        tagged = [(began if i == 0 else self._stops, u) for i, u in enumerate(done)]
        self._open = self._stops if done or not self._segmenter.active else began
        return tagged


class StopGuard:
    """Holds back a motion command from a transcript that crossed a STOP on its way."""

    def __init__(self, window: float = IN_FLIGHT_S, clock: Callable[[], float] = time.monotonic):
        self._window = window
        self._clock = clock
        self._stopped = float("-inf")

    def stop(self) -> None:
        self._stopped = self._clock()

    def blocks(self, action: Action) -> bool:
        return action in MOTION and self._clock() - self._stopped < self._window
