"""Does the lidar still see what the map says it should? No ROS in here.

Grids and points are those of rover_maps.core.
"""

from __future__ import annotations

import math
from collections import deque

import numpy as np

from rover_maps.core import Grid, Match

TOLERANCE = 0.25  # m between a measured range and the range the map predicts
MIN_JUDGED = 60  # rays; with fewer the map says too little here to judge
REACH = 13.0  # m walked through the map: further than the lidar sees


def agreement(grid: Grid, points: np.ndarray, pose: tuple[float, float, float]):
    """(share of the judged rays that fit, how many were judged).

    A ray is walked through the map from `pose`. It is judged if the map has something to say: it
    reaches an obstacle before leaving what is mapped, or the lidar saw something where the map is
    free. A ray that simply goes on into unmapped space says nothing either way.
    """
    if not len(points):
        return 1.0, 0
    ranges = np.hypot(points[:, 0], points[:, 1])
    angles = np.arctan2(points[:, 1], points[:, 0]) + pose[2]
    steps = np.arange(0.15, REACH, grid.resolution / 2)
    column = np.floor(
        (pose[0] - grid.origin[0] + np.cos(angles)[:, None] * steps) / grid.resolution
    ).astype(int)
    row = np.floor(
        (pose[1] - grid.origin[1] + np.sin(angles)[:, None] * steps) / grid.resolution
    ).astype(int)
    height, width = grid.cells.shape
    inside = (column >= 0) & (column < width) & (row >= 0) & (row < height)
    cells = np.where(inside, grid.cells[row.clip(0, height - 1), column.clip(0, width - 1)], -1)

    def first(mask: np.ndarray) -> np.ndarray:
        return np.where(mask.any(axis=1), steps[mask.argmax(axis=1)], np.inf)

    hit, unknown = first(cells >= 50), first(cells < 0)
    seen = hit <= unknown  # the map has an obstacle on this ray before it runs out
    short = ~seen & (ranges < unknown - TOLERANCE)  # something in what the map calls free
    judged = (seen & np.isfinite(hit)) | short
    fits = seen & (np.abs(hit - ranges) < TOLERANCE)
    count = int(judged.sum())
    return (float(fits[judged].mean()) if count else 1.0), count


class Alarm:
    """Raised when the scan has not fitted the map for a while, not on one bad look."""

    def __init__(self, below: float = 0.5, seconds: float = 1.5):
        self.below, self.seconds = below, seconds
        self._since: float | None = None

    def update(self, share: float, judged: int, now: float) -> bool:
        if judged < MIN_JUDGED or share >= self.below:
            self._since = None
            return False
        if self._since is None:
            self._since = now
        return now - self._since >= self.seconds

    def reset(self) -> None:
        self._since = None


class History:
    """Healthy states of a while ago: what was taken just before the alarm may already be wrong."""

    def __init__(self, age: float, keep: int = 4):
        self.age = age
        self._items: deque = deque(maxlen=keep)

    def add(self, now: float, item) -> None:
        self._items.append((now, item))

    def before(self, now: float):
        """The newest item at least `age` old, or None."""
        old = [item for at, item in self._items if now - at >= self.age]
        return old[-1] if old else None

    def clear(self) -> None:
        self._items.clear()


# A wrong position is worse than none: stricter than for loading a map, where the user watches.
SCORE, AMBIGUOUS = 0.75, 0.85


def convincing(first: Match, second: Match) -> bool:
    """Two scans, a moment apart, must name the same spot, and no other spot may come close."""
    return (
        all(m.score >= SCORE and m.runner_up <= AMBIGUOUS * m.score for m in (first, second))
        and math.hypot(first.x - second.x, first.y - second.y) < 0.2
        and abs(math.remainder(first.yaw - second.yaw, math.tau)) < math.radians(10)
    )


def whereabouts(x: float, y: float, places) -> str:
    """ "near area B", from (name, x, y) of the known places."""
    if not places:
        return ""
    name, px, py = min(places, key=lambda p: math.hypot(p[1] - x, p[2] - y))
    metres = math.hypot(px - x, py - y)
    where = "home" if name == "home" else name
    return f"near {where}" if metres < 2.0 else f"{round(metres)} metres from {where}"
