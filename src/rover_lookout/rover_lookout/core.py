"""Which things lie where the floor has been seen empty before.

The floor around the robot is kept as a grid. The depth camera marks the cells where it sees floor,
and cells with something standing in them. What was there when a cell was first looked at belongs
to the building. Something that turns up later, on floor that was seen empty, is reported once.
The lidar plays no part, so a carton below its scan plane counts like anything else.

What has fallen is low. People and vehicles are not, so a thing counts only in looks that show its
top and both its sides: the camera sees only legs of somebody who stands right before it.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

CELL = 0.1  # m
SIZE = 1200  # cells each way, the start in the middle: 60 m in every direction
RANGE = 3.0  # m from the camera; farther off the floor gets too few points
REACH = int(RANGE / CELL) + 3  # cells around the camera that one look can change
FLOOR = 0.025  # m, points lower than this are floor
LOWEST, HIGHEST = 0.06, 0.8  # m, of something lying on the floor
MIN_POINTS = 3  # in a cell, for one look
SEEN_EMPTY = 3  # looks
CONFIRM = 4  # looks with the thing there and none of bare floor in between
MIN_CELLS = 3  # of one object
EDGE = 0.03  # rad: this close to the edge of the image a thing may go on outside it
NEAR_PERSON = 0.8  # m around a tracked person that is ignored
SAME_THING = 0.6  # m: another side of something already reported


@dataclass(frozen=True)
class Found:
    position: tuple[float, float]  # in the map
    points: np.ndarray  # (n, 3) of it in the latest look


def grown(cells: np.ndarray, by: int) -> np.ndarray:
    """The cells and those up to `by` cells away."""
    return cv2.dilate(cells.astype(np.uint8), np.ones((2 * by + 1,) * 2, np.uint8)) > 0


def objects(cells: np.ndarray):
    """The cells of each object. One gap of a cell does not make two of it."""
    if cells.any():
        count, labels = cv2.connectedComponents(grown(cells, 1).astype(np.uint8))
        for label in range(1, count):
            yield (labels == label) & cells


class Floor:
    def __init__(self) -> None:
        self._empty = np.zeros((SIZE, SIZE), np.uint8)  # looks that saw bare floor
        self._usual = np.zeros((SIZE, SIZE), bool)  # something was there from the start
        self._gone = np.zeros((SIZE, SIZE), np.uint8)  # looks that no longer showed it
        self._hits = np.zeros((SIZE, SIZE), np.uint8)  # looks with something new
        self._said: list[tuple[tuple[float, float], np.ndarray]] = []  # position and cells
        self._up = self._aside = 0.0  # rad, how far the camera sees

    def look(
        self, points: np.ndarray, camera: np.ndarray, people: np.ndarray | None = None
    ) -> list[Found]:
        """Takes one depth image, as map points, and returns what has newly been confirmed."""
        middle = np.floor(camera[:2] / CELL).astype(int) + SIZE // 2
        if len(points) == 0 or (np.abs(middle - SIZE // 2) >= SIZE // 2 - REACH).any():
            return []
        cut = self._at_the_edge(points, camera)
        near = np.hypot(*(points[:, :2] - camera[:2]).T) < RANGE
        if people is not None:
            for x, y in people:
                near &= np.hypot(points[:, 0] - x, points[:, 1] - y) > NEAR_PERSON
        points, cut = points[near], cut[near]

        # From here on only the part of the grid around the camera.
        corner, side = middle - REACH, 2 * REACH + 1
        window = np.s_[corner[1] : corner[1] + side, corner[0] : corner[0] + side]
        cells = np.floor(points[:, :2] / CELL).astype(int) + SIZE // 2 - corner
        flat = cells[:, 1] * side + cells[:, 0]

        def count(which: np.ndarray) -> np.ndarray:
            return np.bincount(flat[which], minlength=side * side).reshape(side, side)

        empty, usual, gone, hits = (
            grid[window] for grid in (self._empty, self._usual, self._gone, self._hits)
        )
        standing = (points[:, 2] > LOWEST) & (points[:, 2] < HIGHEST)
        counts = count(standing)
        tall = count(points[:, 2] >= HIGHEST)
        doubtful = (tall > 0) | (count(standing & cut) > 0)
        occupied = (counts >= MIN_POINTS) | (tall >= MIN_POINTS)
        floor = (count(points[:, 2] < FLOOR) > 0) & (counts == 0) & (tall == 0)

        # A few cm of error in the pose must not make the edge of a shelf into news.
        new = occupied & (empty >= SEEN_EMPTY) & ~grown(usual, 2)
        usual |= occupied & (empty < SEEN_EMPTY)
        # A passing robot gets only a few looks: they add up over visits, until bare floor shows.
        for thing in objects(new):
            if not (doubtful & grown(thing, 1)).any():
                hits[thing] = np.minimum(hits[thing], 254) + 1
        hits[floor | grown(usual, 2)] = 0
        empty[floor] = np.minimum(empty[floor], 254) + 1
        # Taken away. The same few cm put a thin sign beside its cells, so not while it is near.
        gone[occupied] = 0
        gone[floor & ~grown(occupied, 2)] += 1
        usual[gone >= SEEN_EMPTY] = False
        gone[~usual] = 0
        # Gone once half of it shows bare floor: a cell at its edge may do so from another side.
        bare = np.zeros((SIZE, SIZE), bool)
        bare[window] = floor
        self._said = [(at, part) for at, part in self._said if bare[tuple(part.T)].mean() < 0.5]

        found = []
        for part in objects(hits >= CONFIRM):
            if part.sum() < MIN_CELLS:
                continue
            usual |= part  # said once
            # Its other cells may still be short of looks: the photo's box takes them in.
            around = grown(part, 2)
            hits[around] = 0
            thing = points[standing & around[cells[:, 1], cells[:, 0]]]
            if len(thing) == 0:
                continue
            x, y = np.median(thing[:, :2], axis=0)
            if all(np.hypot(x - at[0], y - at[1]) > SAME_THING for at, _ in self._said):
                found.append(Found((round(float(x), 2), round(float(y), 2)), thing))
                self._said.append(((x, y), np.argwhere(part) + corner[::-1]))
        return found

    def _at_the_edge(self, points: np.ndarray, camera: np.ndarray) -> np.ndarray:
        """Which points lie at the upper edge of the image or at one of its sides.

        How far the camera sees up and to the sides shows in the images themselves.
        """
        away = points - camera
        distance = np.maximum(np.hypot(away[:, 0], away[:, 1]), 0.01)
        slope = np.arctan2(away[:, 2], distance)
        roughly = np.arctan2(*np.sum(away[:, :2] / distance[:, None], axis=0)[::-1])
        bearing = np.arctan2(away[:, 1], away[:, 0]) - roughly
        bearing = (bearing + np.pi) % (2 * np.pi) - np.pi
        bearing -= (bearing.min() + bearing.max()) / 2
        self._up = max(self._up, float(np.percentile(slope, 99.9)))
        self._aside = max(self._aside, float(bearing.max()))
        return (slope > self._up - EDGE) | (np.abs(bearing) > self._aside - EDGE)


def nearest_place(position, places: dict[str, tuple[float, float]]) -> tuple[str, float] | None:
    if not places:
        return None
    name = min(places, key=lambda n: np.hypot(*np.subtract(places[n], position)))
    return name, round(float(np.hypot(*np.subtract(places[name], position))), 1)
