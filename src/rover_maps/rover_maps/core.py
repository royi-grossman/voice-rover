"""Map files, finding the robot on a saved map from one lidar scan, and comparing two maps.

A grid here is an array of the values of nav_msgs/OccupancyGrid (-1 unknown, 0 free, 100 occupied),
row 0 at the bottom, with its resolution in metres and the map position of cell (0, 0)'s corner.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import yaml

FREE, OCCUPIED, UNKNOWN = 254, 0, 205  # grey levels of map_server's PGM files


@dataclass(frozen=True)
class Grid:
    cells: np.ndarray
    resolution: float
    origin: tuple[float, float]


def save_grid(grid: Grid, folder: Path) -> None:
    """Writes map.pgm and map.yaml, the files of Nav2's map_server."""
    image = np.full(grid.cells.shape, UNKNOWN, np.uint8)
    image[(grid.cells >= 0) & (grid.cells < 50)] = FREE
    image[grid.cells >= 50] = OCCUPIED
    cv2.imwrite(str(folder / "map.pgm"), image[::-1])
    description = {
        "image": "map.pgm",
        "resolution": grid.resolution,
        "origin": [grid.origin[0], grid.origin[1], 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.25,
    }
    (folder / "map.yaml").write_text(yaml.safe_dump(description, sort_keys=False))


def load_grid(folder: Path) -> Grid:
    description = yaml.safe_load((folder / "map.yaml").read_text())
    image = cv2.imread(str(folder / description["image"]), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise FileNotFoundError(folder / description["image"])
    cells = np.full(image.shape, -1, np.int8)
    cells[image >= 250] = 0
    cells[image <= 5] = 100
    x, y = description["origin"][:2]
    return Grid(cells[::-1], float(description["resolution"]), (float(x), float(y)))


@dataclass(frozen=True)
class Match:
    x: float
    y: float
    yaw: float
    score: float  # the part of the lidar's rays that end where the map says they should
    runner_up: float  # the best score of a clearly different pose

    @property
    def sure(self) -> bool:
        return self.score >= MIN_SCORE and self.runner_up <= AMBIGUOUS * self.score


COARSE = 0.1  # m
YAW_STEP = math.radians(2)
MIN_SCORE, AMBIGUOUS = 0.6, 0.9
AGREE = 0.2  # m between a measured range and the range the map predicts
APART, TURNED = 0.75, math.radians(20)  # what makes a pose clearly different
NEAR_DISTANCE, NEAR_TURN = 1.0, math.radians(30)  # how rough a given position may be


def likelihood(grid: Grid, sigma: float) -> np.ndarray:
    """For every cell, how well a lidar point there fits: 1 on an obstacle, less beside it."""
    free = (grid.cells < 50).astype(np.uint8)
    distance = cv2.distanceTransform(free, cv2.DIST_L2, 5) * grid.resolution
    return np.exp(-0.5 * (distance / sigma) ** 2).astype(np.float32)


def _fit(field: np.ndarray, grid: Grid, points: np.ndarray, pose: np.ndarray) -> np.ndarray:
    """Mean likelihood of the scan for each pose (n, 3)."""
    c, s = np.cos(pose[:, 2:3]), np.sin(pose[:, 2:3])
    x = pose[:, 0:1] + c * points[:, 0] - s * points[:, 1]
    y = pose[:, 1:2] + s * points[:, 0] + c * points[:, 1]
    column = np.floor((x - grid.origin[0]) / grid.resolution).astype(int)
    row = np.floor((y - grid.origin[1]) / grid.resolution).astype(int)
    inside = (column >= 0) & (column < field.shape[1]) & (row >= 0) & (row < field.shape[0])
    values = np.where(inside, field[row.clip(0, field.shape[0] - 1),
                                    column.clip(0, field.shape[1] - 1)], 0.0)  # fmt: skip
    return values.mean(axis=1)


def _agreement(grid: Grid, points: np.ndarray, pose: np.ndarray) -> float:
    """The part of the rays whose length the map predicts from this pose.

    Stricter than the fit of the end points: it also counts against a pose from which a ray would
    have hit something earlier.
    """
    ranges = np.hypot(*points.T)
    angles = np.arctan2(points[:, 1], points[:, 0]) + pose[2]
    steps = np.arange(0.15, ranges.max() + AGREE, grid.resolution / 2)
    column = np.floor(
        (pose[0] - grid.origin[0] + np.cos(angles)[:, None] * steps) / grid.resolution
    ).astype(int)
    row = np.floor(
        (pose[1] - grid.origin[1] + np.sin(angles)[:, None] * steps) / grid.resolution
    ).astype(int)
    height, width = grid.cells.shape
    inside = (column >= 0) & (column < width) & (row >= 0) & (row < height)
    hit = inside & (grid.cells[row.clip(0, height - 1), column.clip(0, width - 1)] >= 50)
    expected = np.where(hit.any(axis=1), steps[hit.argmax(axis=1)], np.inf)
    return float((np.abs(expected - ranges) < AGREE).mean())


def _different(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    turned = np.abs(np.angle(np.exp(1j * (a[:, 2] - b[2]))))
    return (np.hypot(a[:, 0] - b[0], a[:, 1] - b[1]) > APART) | (turned > TURNED)


def locate(grid: Grid, points: np.ndarray, near: tuple[float, float, float] | None = None) -> Match:
    """Where the robot stands, from the points (n, 2) of one scan in its own frame.

    Every heading in steps of 2 degrees and every free cell of 10 cm is tried, then the best are
    refined. No first guess is needed; the runner-up tells a building that looks alike in two
    places. With `near` (x, y, yaw) only poses within 1 m and 30 degrees of it are tried, for a spot
    that looks like others.
    """
    field = likelihood(grid, 0.15)
    step = max(1, round(COARSE / grid.resolution))
    cell = step * grid.resolution
    height, width = (field.shape[0] // step) * step, (field.shape[1] // step) * step

    def shrink(array: np.ndarray) -> np.ndarray:
        return array[:height, :width].reshape(height // step, step, width // step, step)

    coarse = shrink(field).max(axis=(1, 3))
    free = shrink((grid.cells >= 0) & (grid.cells < 50)).all(axis=(1, 3))
    headings = np.arange(-math.pi, math.pi, YAW_STEP)
    if near is not None:
        column = grid.origin[0] + (np.arange(free.shape[1]) + 0.5) * cell
        row = grid.origin[1] + (np.arange(free.shape[0]) + 0.5) * cell
        free = free & (np.hypot(column - near[0], row[:, None] - near[1]) <= NEAR_DISTANCE)
        headings = near[2] + np.arange(-NEAR_TURN, NEAR_TURN + 1e-6, YAW_STEP)
    reach = int(np.hypot(*points.T).max() / cell) + 2
    padded = cv2.copyMakeBorder(coarse, reach, reach, reach, reach, cv2.BORDER_CONSTANT, value=0)
    candidates = []
    for yaw in headings:
        c, s = math.cos(yaw), math.sin(yaw)
        u = np.floor((c * points[:, 0] - s * points[:, 1]) / cell + 0.5).astype(int) + reach
        v = np.floor((s * points[:, 0] + c * points[:, 1]) / cell + 0.5).astype(int) + reach
        template = np.zeros((2 * reach + 1, 2 * reach + 1), np.float32)
        np.add.at(template, (v, u), 1.0)
        scores = cv2.matchTemplate(padded, template, cv2.TM_CCORR) / len(points)
        scores[~free] = 0.0
        for _ in range(3):  # the best few spots of this heading
            _, best, _, (column, row) = cv2.minMaxLoc(scores)
            x = grid.origin[0] + (column + 0.5) * cell
            y = grid.origin[1] + (row + 0.5) * cell
            candidates.append((best, x, y, yaw))
            cv2.circle(scores, (column, row), int(APART / cell), 0.0, -1)
    candidates.sort(reverse=True)

    fine = likelihood(grid, 0.07)
    offsets = np.array(
        np.meshgrid(
            np.arange(-0.1, 0.101, 0.025),
            np.arange(-0.1, 0.101, 0.025),
            np.radians(np.arange(-2.0, 2.01, 0.5)),
        )
    ).reshape(3, -1).T  # fmt: skip
    refined: list[tuple[float, np.ndarray]] = []
    for _, x, y, yaw in candidates[:60]:
        poses = offsets + (x, y, yaw)
        scores = _fit(fine, grid, points, poses)
        refined.append((float(scores.max()), poses[scores.argmax()]))
    refined = [(_agreement(grid, points, p), p) for _, p in refined]
    score, pose = max(refined, key=lambda r: r[0])
    others = np.array([p for _, p in refined])
    different = _different(others, pose)
    runner_up = max((r[0] for r, far in zip(refined, different, strict=True) if far), default=0.0)
    yaw = math.remainder(float(pose[2]), math.tau)
    return Match(float(pose[0]), float(pose[1]), yaw, score, runner_up)


def compare(old: Grid, new: Grid, tolerance: float = 0.15) -> tuple[np.ndarray, int, int]:
    """A picture of what differs between two maps of the same frame, and how many cells each way.

    Cells both maps know are judged. Red: occupied only in the new one. Orange: only in the old.
    """
    if abs(old.resolution - new.resolution) > 1e-6:
        raise ValueError("the maps have different resolutions")
    resolution = old.resolution
    shift = [round((n - o) / resolution) for o, n in zip(old.origin, new.origin, strict=True)]
    left, bottom = min(0, shift[0]), min(0, shift[1])
    width = max(old.cells.shape[1], shift[0] + new.cells.shape[1]) - left
    height = max(old.cells.shape[0], shift[1] + new.cells.shape[0]) - bottom

    def place(cells: np.ndarray, column: int, row: int) -> np.ndarray:
        out = np.full((height, width), -1, np.int8)
        out[row : row + cells.shape[0], column : column + cells.shape[1]] = cells
        return out

    a = place(old.cells, -left, -bottom)
    b = place(new.cells, shift[0] - left, shift[1] - bottom)
    kernel = np.ones((2 * round(tolerance / resolution) + 1,) * 2, np.uint8)
    near_a = cv2.dilate((a >= 50).astype(np.uint8), kernel) > 0
    near_b = cv2.dilate((b >= 50).astype(np.uint8), kernel) > 0
    known = (a >= 0) & (b >= 0)
    added = known & (b >= 50) & ~near_a
    gone = known & (a >= 50) & ~near_b
    picture = np.full((height, width, 3), 205, np.uint8)
    picture[(a >= 0) | (b >= 0)] = (245, 245, 245)
    picture[(a >= 50) | (b >= 50)] = (60, 60, 60)
    picture[added] = (40, 40, 230)
    picture[gone] = (0, 165, 255)
    return picture[::-1], int(added.sum()), int(gone.sum())
