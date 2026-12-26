"""Lanes over the floor in front of a place, and how much of it has been covered. No ROS in here.

A grid is an array of nav_msgs/OccupancyGrid values (-1 unknown, 0 free, 100 occupied), row 0 at
the bottom, with its resolution and the map position of cell (0, 0)'s corner.

The area is a rectangle in front of the sign of a place: WIDTH along the sign's wall, DEPTH away
from it. The robot goes along it in lanes, back and forth (boustrophedon).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

WIDTH, DEPTH = 4.0, 3.0  # m
AHEAD = 0.3  # m the area reaches past the spot where the robot stands to read the sign
SPACING = 0.4  # m between lanes; the robot is 0.46 m wide
CLEARANCE = 0.35  # m a lane keeps from anything, the planner's margin
BRUSH = 0.23  # m to either side of the robot's middle that counts as swept: its width
SHORTEST = 0.4  # m; a shorter piece of a lane is not worth the turns


@dataclass(frozen=True)
class Grid:
    cells: np.ndarray
    resolution: float
    origin: tuple[float, float]


@dataclass(frozen=True)
class Area:
    """A rectangle: `centre`, the direction of its depth axis, and its sides."""

    centre: tuple[float, float]
    yaw: float
    depth: float = DEPTH
    width: float = WIDTH

    def to_map(self, along: np.ndarray, across: np.ndarray):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (
            self.centre[0] + c * along - s * across,
            self.centre[1] + s * along + c * across,
        )

    def contains(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = x - self.centre[0], y - self.centre[1]
        return (np.abs(c * dx + s * dy) <= self.depth / 2) & (
            np.abs(c * dy - s * dx) <= self.width / 2
        )


def wall_direction(grid: Grid) -> float | None:
    """The direction the walls in the map run, modulo a right angle; None if there are none."""
    walls = (grid.cells >= 50).astype(np.uint8) * 255
    lines = cv2.HoughLinesP(walls, 1, math.pi / 360, 30, minLineLength=30, maxLineGap=3)
    if lines is None:
        return None
    x1, y1, x2, y2 = lines.reshape(-1, 4).T.astype(float)
    angle, length = np.arctan2(y2 - y1, x2 - x1), np.hypot(x2 - x1, y2 - y1)
    # Averaged as vectors turned four times as fast: then directions a right angle apart agree.
    return float(np.angle((length * np.exp(4j * angle)).sum()) / 4)


def squared(yaw: float, walls: float | None) -> float:
    """`yaw` turned to the nearest direction along or across the walls."""
    if walls is None:
        return yaw
    return walls + round((yaw - walls) / (math.pi / 2)) * math.pi / 2


def area_of(x: float, y: float, yaw: float) -> Area:
    """The area of a place, from the pose the robot stands in to face its sign."""
    back = DEPTH / 2 - AHEAD
    return Area((x - back * math.cos(yaw), y - back * math.sin(yaw)), yaw)


def _cells(grid: Grid, x: np.ndarray, y: np.ndarray):
    column = np.floor((x - grid.origin[0]) / grid.resolution).astype(int)
    row = np.floor((y - grid.origin[1]) / grid.resolution).astype(int)
    height, width = grid.cells.shape
    inside = (column >= 0) & (column < width) & (row >= 0) & (row < height)
    return row.clip(0, height - 1), column.clip(0, width - 1), inside


def _centres(grid: Grid):
    height, width = grid.cells.shape
    x = grid.origin[0] + (np.arange(width) + 0.5) * grid.resolution
    y = grid.origin[1] + (np.arange(height) + 0.5) * grid.resolution
    return np.meshgrid(x, y)


def floor(grid: Grid, area: Area) -> np.ndarray:
    """The cells of the area that are free floor: what there is to sweep."""
    x, y = _centres(grid)
    return area.contains(x, y) & (grid.cells >= 0) & (grid.cells < 50)


def room(grid: Grid) -> np.ndarray:
    """Where the middle of the robot may be: CLEARANCE away from everything that is not free."""
    free = ((grid.cells >= 0) & (grid.cells < 50)).astype(np.uint8)
    return cv2.distanceTransform(free, cv2.DIST_L2, 5) * grid.resolution >= CLEARANCE


def lanes(grid: Grid, area: Area) -> list[tuple[tuple[float, float], tuple[float, float]]]:
    """The pieces to drive, (start, end) in the map, in order: lane by lane, back and forth."""
    allowed = room(grid)
    count = max(1, round(area.depth / SPACING))
    step = grid.resolution
    across = np.arange(-area.width / 2, area.width / 2 + step / 2, step)
    found = []
    for i in range(count):
        along = -area.depth / 2 + (i + 0.5) * area.depth / count
        x, y = area.to_map(np.full_like(across, along), across)
        row, column, inside = _cells(grid, x, y)
        open_ = np.append(allowed[row, column] & inside, False)
        pieces, start = [], None
        for j, free in enumerate(open_):
            if free and start is None:
                start = j
            elif not free and start is not None:
                if across[j - 1] - across[start] >= SHORTEST:
                    a, b = (start, j - 1)
                    pieces.append(((float(x[a]), float(y[a])), (float(x[b]), float(y[b]))))
                start = None
        if len(found) % 2:  # back the other way
            pieces = [(b, a) for a, b in reversed(pieces)]
        if pieces:
            found.append(pieces)
    return [piece for lane in found for piece in lane]


def swept(grid: Grid, path: list[tuple[float, float]]) -> np.ndarray:
    """Cells within BRUSH of the way the robot's middle went."""
    mask = np.zeros(grid.cells.shape, np.uint8)
    if path:
        points = (np.array(path) - grid.origin) / grid.resolution - 0.5
        thickness = max(1, round(2 * BRUSH / grid.resolution))
        cv2.polylines(mask, [points.round().astype(np.int32)], False, 1, thickness)
    return mask.astype(bool)


def swept_from(grid: Grid, middles: np.ndarray) -> np.ndarray:
    """Cells the brush touches when the robot's middle may be on any of the `middles`."""
    size = 2 * round(BRUSH / grid.resolution) + 1
    brush = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
    return cv2.dilate(middles.astype(np.uint8), brush).astype(bool)


def share(grid: Grid, area: Area, path: list[tuple[float, float]]) -> float:
    """The part of the area's free floor the robot has gone over, 0 to 1."""
    todo = floor(grid, area)
    return float((todo & swept(grid, path)).sum() / todo.sum()) if todo.any() else 0.0
