"""Zones drawn on the map, and the filter masks Nav2 reads. No ROS in here."""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass

import numpy as np

KEEPOUT, SLOW = "keepout", "slow"
RESOLUTION = 0.05  # m, as the costmaps
# The planner steers the robot's centre: half its width and a little more keeps the body outside.
MARGIN = 0.3  # m added around a keep-out zone
MIN_SIDE, MAX_SIDE = 0.2, 30.0  # m
LIMIT = 20  # zones
# Nav2's speed filter keeps the last limit while the robot is outside its mask, so that mask must
# always cover wherever the robot can be, also when there are no zones left.
SPEED_SIDE = 80.0  # m, centred on the map's origin
SPEED_RESOLUTION = 0.1  # m


@dataclass(frozen=True)
class Zone:
    kind: str
    min_x: float
    min_y: float
    max_x: float
    max_y: float

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        return (
            self.min_x - margin <= x <= self.max_x + margin
            and self.min_y - margin <= y <= self.max_y + margin
        )


class Refused(ValueError):
    """A request that is not carried out; the message is meant to be said aloud."""


def apply(zones: list[Zone], text: str, robot: tuple[float, float] | None) -> list[Zone]:
    """The zones after a request: {"op": "add", "kind": ..., "from": [x, y], "to": [x, y]}
    or {"op": "clear"}."""
    try:
        request = json.loads(text)
        if request["op"] == "clear":
            return []
        (ax, ay), (bx, by) = request["from"], request["to"]
        kind = request["kind"]
        corners = [float(v) for v in (ax, ay, bx, by)]
        valid = request["op"] == "add" and kind in (KEEPOUT, SLOW)
    except (ValueError, KeyError, TypeError):
        valid = False
    if not valid or not all(math.isfinite(v) and abs(v) < SPEED_SIDE / 2 for v in corners):
        raise Refused("I did not understand that zone.")
    ax, ay, bx, by = corners
    zone = Zone(kind, min(ax, bx), min(ay, by), max(ax, bx), max(ay, by))
    sides = (zone.max_x - zone.min_x, zone.max_y - zone.min_y)
    if min(sides) < MIN_SIDE or max(sides) > MAX_SIDE:
        raise Refused("That zone is too small or too large.")
    if len(zones) >= LIMIT:
        raise Refused("There are too many zones. Clear them first.")
    if kind == KEEPOUT:
        if robot is None:
            raise Refused("I do not know where I am yet.")
        if zone.contains(*robot, margin=MARGIN + 0.1):
            raise Refused("I am inside that zone, so I did not add it.")
    return [*zones, zone]


def keepout_mask(zones: list[Zone]) -> tuple[np.ndarray, float, float]:
    """100 in the keep-out zones and their margin, 0 elsewhere, and the lower left corner."""
    chosen = [z for z in zones if z.kind == KEEPOUT]
    if not chosen:
        return np.zeros((1, 1), np.int8), 0.0, 0.0
    left = min(z.min_x for z in chosen) - MARGIN
    bottom = min(z.min_y for z in chosen) - MARGIN
    width = math.ceil((max(z.max_x for z in chosen) + MARGIN - left) / RESOLUTION)
    height = math.ceil((max(z.max_y for z in chosen) + MARGIN - bottom) / RESOLUTION)
    grid = np.zeros((height, width), np.int8)
    _fill(grid, chosen, left, bottom, RESOLUTION, MARGIN, 100)
    return grid, left, bottom


def speed_mask(zones: list[Zone], percent: int) -> tuple[np.ndarray, float, float]:
    """`percent` in the slow zones, 0 (no limit) everywhere else."""
    corner = -SPEED_SIDE / 2
    cells = round(SPEED_SIDE / SPEED_RESOLUTION)
    grid = np.zeros((cells, cells), np.int8)
    chosen = [z for z in zones if z.kind == SLOW]
    _fill(grid, chosen, corner, corner, SPEED_RESOLUTION, 0.0, percent)
    return grid, corner, corner


def _fill(grid, zones, left, bottom, resolution, margin, value) -> None:
    for z in zones:
        col0 = max(0, int((z.min_x - margin - left) / resolution))
        row0 = max(0, int((z.min_y - margin - bottom) / resolution))
        col1 = math.ceil((z.max_x + margin - left) / resolution)
        row1 = math.ceil((z.max_y + margin - bottom) / resolution)
        grid[row0:row1, col0:col1] = value


def encode(zones: list[Zone]) -> str:
    return json.dumps([asdict(z) for z in zones])
