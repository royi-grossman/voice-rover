"""Narrow aisles in the robots' own map, and whose turn it is. Without ROS.

The rule: an aisle too narrow for two robots belongs to the one that is in it, else to the one that
wanted to enter first, at the same moment to the lower number. It is free again when that robot is
out and does not want in. Everybody else waits in front of it.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field

import cv2
import numpy as np

# m. Each robot's centre needs 0.5 m to every side (robot_radius in nav2.yaml), so two abreast need
# 2.0 m; the rest is for map cells and tracking.
PASSING_WIDTH = 2.2
ROBOT_HALF = 0.4  # m, a robot's centre does not get nearer to a wall
MIN_LENGTH = 1.5  # m, shorter ones are doorways and gaps between things
MARGIN = 0.4  # m round an aisle that still count as being in it
LOOK_AHEAD = 2.0  # m of the path in which an aisle is asked for
SILENT = 3.0  # s without news from a mission, which reports twice a second while it is at work
MIN_INSIDE = 0.4  # m of the path that must lie in it: passing its end is not entering


class Aisles:
    """The aisles of an occupancy grid (-1 unknown, 0 free ... 100 occupied)."""

    def __init__(self, cells: np.ndarray, resolution: float, origin: tuple[float, float]):
        self.resolution, self.origin = resolution, origin
        free = ((cells >= 0) & (cells < 50)).astype(np.uint8)
        # Single occupied or unknown cells on open floor are noise, no walls.
        free = cv2.morphologyEx(free, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        free = np.pad(free, 1)
        distance = cv2.distanceTransform(free, cv2.DIST_L2, 5) * resolution
        # Floor that a disc as wide as two robots can cover without touching anything.
        middles = (distance >= PASSING_WIDTH / 2).astype(np.uint8)
        wide = np.zeros_like(free, dtype=bool)
        if middles.any():
            wide = cv2.distanceTransform(1 - middles, cv2.DIST_L2, 5) * resolution
            wide = wide < PASSING_WIDTH / 2 + resolution
        narrow = ((distance >= ROBOT_HALF) & ~wide).astype(np.uint8)
        count, labels = cv2.connectedComponents(narrow)
        self.labels = np.zeros_like(labels)
        self.count = 0
        for label in range(1, count):
            ys, xs = np.nonzero(labels == label)
            points = np.column_stack([xs, ys]).astype(np.float32)
            if max(cv2.minAreaRect(points)[1]) * resolution < MIN_LENGTH:
                continue
            self.count += 1
            grown = cv2.distanceTransform((labels != label).astype(np.uint8), cv2.DIST_L2, 5)
            near = (grown * resolution < MARGIN) & (free > 0) & (self.labels == 0)
            self.labels[near] = self.count
        self.labels = self.labels[1:-1, 1:-1]

    def at(self, x: float, y: float) -> int:
        """Number of the aisle at a point of the map, 0 for none."""
        column = math.floor((x - self.origin[0]) / self.resolution)
        row = math.floor((y - self.origin[1]) / self.resolution)
        inside = 0 <= row < self.labels.shape[0] and 0 <= column < self.labels.shape[1]
        return int(self.labels[row, column]) if inside else 0

    def ahead(self, x: float, y: float, path: Sequence[tuple[float, float]]) -> int:
        """The next aisle the path enters within LOOK_AHEAD, other than the one at (x, y)."""
        if not path:
            return 0
        here = self.at(x, y)
        start = min(range(len(path)), key=lambda i: math.dist(path[i], (x, y)))
        driven, inside = 0.0, {}
        for a, b in zip(path[start:], path[start + 1 :], strict=False):
            step = math.dist(a, b)
            driven += step
            if driven > LOOK_AHEAD + MIN_INSIDE:
                break
            aisle = self.at(*b)
            if aisle and aisle != here:
                inside[aisle] = inside.get(aisle, 0.0) + step
                if inside[aisle] >= MIN_INSIDE:
                    return aisle
        return 0


@dataclass
class Traveller:
    """What one robot has told: where it is, where it is going, and by which way."""

    at: tuple[float, float] | None = None
    path: Sequence[tuple[float, float]] = ()
    goal: str = ""
    driving: bool = False
    heard: float = -math.inf
    wanted: int = 0  # the aisle it wants into next

    def status(self, now: float, driving: bool, goal: str) -> None:
        if not driving or goal != self.goal:  # the way to the old goal says nothing any more
            self.path, self.wanted = (), 0
        self.driving, self.goal, self.heard = driving, goal, now

    def look(self, aisles: Aisles, now: float, waiting: bool) -> int:
        """The aisle this robot wants into, 0 for none."""
        if self.at is None or not self.driving or now - self.heard > SILENT:
            self.path, self.wanted = (), 0  # a mission that has died wants nothing
        elif not (waiting and self.wanted):  # who waits has no plan, but still wants in
            self.wanted = aisles.ahead(*self.at, self.path)
        return self.wanted


@dataclass
class Traffic:
    """Who may use which aisle."""

    owners: dict[int, str] = field(default_factory=dict)

    def step(self, inside: dict[str, int], wants: dict[str, int]) -> dict[str, str]:
        """Whom each robot waits for ("": nobody), from the aisles they are in and want next."""
        for aisle, owner in list(self.owners.items()):
            if aisle not in (inside.get(owner), wants.get(owner)):
                del self.owners[aisle]
        robots = sorted(inside)
        for robot in robots:
            aisle = inside[robot]
            if aisle and inside.get(self.owners.get(aisle)) != aisle:
                self.owners[aisle] = robot
        waits = dict.fromkeys(robots, "")
        for robot in robots:
            aisle = wants.get(robot, 0)
            if aisle and self.owners.setdefault(aisle, robot) != robot:
                waits[robot] = self.owners[aisle]
        return waits
