"""Rates, ages, candidate motions and the camera's projection, without ROS."""

from __future__ import annotations

import struct
from collections import deque
from collections.abc import Sequence

import numpy as np


def stamp_of(raw: bytes) -> float:
    """The time in the header of a serialised message that begins with one, without the rest.

    CDR, little endian: four bytes that say so, then seconds and nanoseconds. Images and scans are
    timed this way for next to nothing.
    """
    seconds, nanoseconds = struct.unpack_from("<iI", raw, 4)
    return seconds + nanoseconds * 1e-9


class Stream:
    """How often something arrives and how old the newest of it is, in simulated time."""

    def __init__(self, window: float = 4.0):
        self._window = window
        self._stamps: deque[float] = deque()

    def add(self, stamp: float) -> None:
        if self._stamps and stamp < self._stamps[-1]:  # a new run
            self._stamps.clear()
        self._stamps.append(stamp)
        while stamp - self._stamps[0] > self._window:
            self._stamps.popleft()

    def rate(self, now: float) -> float:
        """Hz. Falls when nothing comes any more."""
        if len(self._stamps) < 2:
            return 0.0
        last = self._stamps[-1]
        spacing = (last - self._stamps[0]) / (len(self._stamps) - 1)
        silent = now - last
        if silent > self._window:
            return 0.0
        return 1.0 / max(spacing, silent / 2.0, 1e-3)

    def age(self, now: float) -> float:
        """Seconds, -1 before the first."""
        return max(0.0, now - self._stamps[-1]) if self._stamps else -1.0


def split(points: np.ndarray, each: int) -> np.ndarray:
    """N x 2 points of one motion after another as motions x each x 2; what is left over goes."""
    whole = len(points) // each if each > 0 else 0
    return points[: whole * each].reshape(whole, each, 2)


def spread(motions: np.ndarray, most: int) -> np.ndarray:
    """At most so many of the motions, evenly picked."""
    if len(motions) <= most:
        return motions
    return motions[np.linspace(0, len(motions) - 1, most).round().astype(int)]


def rotation(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def chain(parents: dict, frame: str, root: str) -> tuple[np.ndarray, np.ndarray] | None:
    """Pose of `frame` in `root` along fixed joints. `parents`: child: (parent, R, t)."""
    turn, at = np.eye(3), np.zeros(3)
    for _ in range(20):
        if frame == root:
            return turn, at
        if frame not in parents:
            return None
        frame, r, t = parents[frame]
        turn, at = r @ turn, r @ at + t
    return None


def projection(camera: Sequence[float], turn: np.ndarray, at: np.ndarray) -> np.ndarray:
    """3x4: from a point of the root frame to (u w, v w, w)."""
    return np.array(camera).reshape(3, 3) @ np.column_stack((turn.T, -turn.T @ at))
