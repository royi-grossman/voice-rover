"""How well a lidar scan fits the map from where the robot believes it is, and what follows.

Measured in the simulator: at the true pose the fit is 0.89 or more while driving; 20 cm off it is
mostly below 0.8, 10 degrees off below 0.5. A few cm or an error of 10 cm does not show.

A good fit is no proof: while SLAM is mapping it writes new scans where the robot believes it is,
and the map then agrees with a wrong position.
"""

from __future__ import annotations

import cv2
import numpy as np

NEAR = 2  # cells: a lidar point within 10 cm of an obstacle of the map fits
RANGE = 8.0  # m
ENOUGH = 40  # points that can be judged
UNSURE, SURE = 0.8, 0.88  # fit below which to doubt, and above which to trust again
LOOKS = 3  # in a row


def obstacles(cells: np.ndarray) -> np.ndarray:
    """The map's obstacles, widened by NEAR cells."""
    kernel = np.ones((2 * NEAR + 1,) * 2, np.uint8)
    return cv2.dilate((cells >= 50).astype(np.uint8), kernel) > 0


def fit(
    cells: np.ndarray,
    near: np.ndarray,
    origin: tuple[float, float],
    resolution: float,
    points: np.ndarray,
) -> float | None:
    """The part of the points (n, 2, in the map) that lie on an obstacle of the map.

    Only points where the map has something to say count: unmapped ground can neither agree nor
    disagree. None with too few of those.
    """
    column = np.floor((points[:, 0] - origin[0]) / resolution).astype(int)
    row = np.floor((points[:, 1] - origin[1]) / resolution).astype(int)
    inside = (column >= 0) & (row >= 0) & (row < cells.shape[0]) & (column < cells.shape[1])
    hit = np.zeros(len(points), bool)
    hit[inside] = near[row[inside], column[inside]]
    known = np.zeros(len(points), bool)
    known[inside] = cells[row[inside], column[inside]] >= 0
    judged = known | hit
    if judged.sum() < ENOUGH:
        return None
    return float(hit[judged].mean())


class Doubt:
    """Changes its mind only after several looks that agree."""

    def __init__(self) -> None:
        self.unsure = False
        self._against = 0

    def look(self, value: float | None) -> bool:
        """Takes one fit; True if `unsure` has just changed."""
        if value is None:
            return False
        speaks_against = value > SURE if self.unsure else value < UNSURE
        self._against = self._against + 1 if speaks_against else 0
        if self._against < LOOKS:
            return False
        self.unsure, self._against = not self.unsure, 0
        return True
