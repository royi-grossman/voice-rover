"""Where the robot has been and where things moved, as two grids. No ROS in here.

A lidar return counts as movement when it lands in a place that earlier scans looked through:
whatever is there now was not there before. Walls and shelves are never looked through, and
something that stays becomes part of the surroundings after a few scans.
"""

from __future__ import annotations

import numpy as np

FINE = 0.1  # m, cell of the grid that remembers what was seen through
HEAT = 0.25  # m, cell of the two heat maps
SIZE = 60.0  # m, side of the square they all cover, centred on the map's origin
FREE_SCANS = 8  # looked through this often before a return there counts
FREE_LIMIT = 40
HIT_COST = 4  # free evidence a return takes away, so that what stays is soon forgotten
MARGIN = 0.3  # m before a return in which nothing counts as seen through
MAX_RANGE = 8.0  # m


class Heat:
    def __init__(self) -> None:
        self._fine_cells = round(SIZE / FINE)
        cells = round(SIZE / HEAT)
        self._free = np.zeros((self._fine_cells, self._fine_cells), np.int16)
        self.robot = np.zeros((cells, cells), np.float32)  # seconds
        self.moving = np.zeros((cells, cells), np.float32)  # scans

    def add_robot(self, x: float, y: float, seconds: float) -> None:
        row, col, inside = _cells(np.array([x]), np.array([y]), HEAT, len(self.robot))
        self.robot[row[inside], col[inside]] += seconds

    def add_scan(
        self, x: float, y: float, angles: np.ndarray, ranges: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray]:
        """One scan taken at (x, y), angles in the map frame. Returns where something moved."""
        hit = np.isfinite(ranges) & (ranges > 0.1) & (ranges < MAX_RANGE)
        reach = np.where(hit, ranges - MARGIN, 0.0)
        reach[np.isposinf(ranges)] = MAX_RANGE  # nothing there at all
        cos, sin = np.cos(angles), np.sin(angles)

        end_x, end_y = x + ranges[hit] * cos[hit], y + ranges[hit] * sin[hit]
        row, col, inside = _cells(end_x, end_y, FINE, self._fine_cells)
        end_x, end_y, row, col = end_x[inside], end_y[inside], row[inside], col[inside]
        # The neighbours as well: at the edge of a wall the pose error alone crosses a cell.
        moved = np.ones(len(row), bool)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                r = np.clip(row + dr, 0, self._fine_cells - 1)
                c = np.clip(col + dc, 0, self._fine_cells - 1)
                moved &= self._free[r, c] >= FREE_SCANS

        self._look_through(x, y, cos, sin, reach)
        self._free[row, col] = np.maximum(self._free[row, col] - HIT_COST, 0)

        moved_x, moved_y = end_x[moved], end_y[moved]
        heat_row, heat_col, _ = _cells(moved_x, moved_y, HEAT, len(self.moving))
        # Once per scan and cell, so that a near object does not count more than a far one.
        once = np.unique(np.stack([heat_row, heat_col]), axis=1)
        self.moving[once[0], once[1]] += 1.0
        return moved_x, moved_y

    def _look_through(self, x, y, cos, sin, reach) -> None:
        steps = np.arange(0.0, MAX_RANGE, FINE * 0.8)[:, None]
        valid = steps < reach[None, :]
        px = (x + steps * cos[None, :])[valid]
        py = (y + steps * sin[None, :])[valid]
        row, col, inside = _cells(px, py, FINE, self._fine_cells)
        seen = np.zeros(self._free.shape, bool)
        seen[row[inside], col[inside]] = True
        self._free[seen] = np.minimum(self._free[seen] + 1, FREE_LIMIT)


def _cells(x: np.ndarray, y: np.ndarray, size: float, count: int):
    col = np.floor((x + SIZE / 2) / size).astype(int)
    row = np.floor((y + SIZE / 2) / size).astype(int)
    inside = (row >= 0) & (row < count) & (col >= 0) & (col < count)
    return np.clip(row, 0, count - 1), np.clip(col, 0, count - 1), inside


def shade(heat: np.ndarray, floor: float) -> tuple[np.ndarray, int, int]:
    """0..100 on a log scale up to the hottest cell, cut down to the cells that have any.

    Returns the cut-out and the row and column of its first cell. Below `floor` a cell is empty.
    """
    used = heat >= floor
    if not used.any():
        return np.zeros((1, 1), np.int8), 0, 0
    rows, cols = np.flatnonzero(used.any(axis=1)), np.flatnonzero(used.any(axis=0))
    cut = np.where(used, heat, 0.0)[rows[0] : rows[-1] + 1, cols[0] : cols[-1] + 1]
    top = max(float(cut.max()), floor * 5)  # a single weak cell must not look hot
    values = np.where(cut > 0, 1 + 99 * np.log1p(cut) / np.log1p(top), 0)
    return values.astype(np.int8), int(rows[0]), int(cols[0])
