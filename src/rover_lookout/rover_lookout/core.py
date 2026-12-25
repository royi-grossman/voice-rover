"""Which things stand where the floor has been seen empty before.

The floor around the robot is kept as a grid. The depth camera marks the cells where it sees floor,
and cells with something standing in them. What was there when a cell was first looked at belongs
to the building. Something that turns up later, on floor that was seen empty, is reported once.
The lidar plays no part, so a carton below its scan plane counts like anything else.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

CELL = 0.1  # m
SIZE = 1200  # cells each way, the start in the middle: 60 m in every direction
RANGE = 3.0  # m from the camera; farther off the floor gets too few points
FLOOR = 0.025  # m, points lower than this are floor
LOWEST, HIGHEST = 0.06, 0.8  # m, of something standing on the floor
MIN_POINTS = 3  # in a cell, for one look
SEEN_EMPTY = 3  # looks
CONFIRM = 4  # looks with the thing there and none of bare floor in between
MIN_CELLS = 3  # of one object
NEAR_PERSON = 0.8  # m around a tracked person that is ignored
SAME_THING = 0.6  # m: another side of something already reported


@dataclass(frozen=True)
class Found:
    position: tuple[float, float]  # in the map
    points: np.ndarray  # (n, 3) of it in the latest look


class Floor:
    def __init__(self) -> None:
        self._empty = np.zeros((SIZE, SIZE), np.uint8)  # looks that saw bare floor
        self._usual = np.zeros((SIZE, SIZE), np.uint8)  # something was there from the start
        self._hits = np.zeros((SIZE, SIZE), np.uint8)  # looks with something new
        self._said: list[tuple[tuple[float, float], np.ndarray]] = []  # position and cells

    def look(
        self, points: np.ndarray, camera: np.ndarray, people: np.ndarray | None = None
    ) -> list[Found]:
        """Takes one depth image, as map points, and returns what has newly been confirmed."""
        near = np.hypot(*(points[:, :2] - camera[:2]).T) < RANGE
        near &= (np.abs(points[:, :2]) < SIZE * CELL / 2 - 1).all(axis=1)
        if people is not None:
            for x, y in people:
                near &= np.hypot(points[:, 0] - x, points[:, 1] - y) > NEAR_PERSON
        points = points[near]
        cells = np.floor(points[:, :2] / CELL).astype(int) + SIZE // 2
        flat = cells[:, 1] * SIZE + cells[:, 0]

        standing = (points[:, 2] > LOWEST) & (points[:, 2] < HIGHEST)
        counts = np.bincount(flat[standing], minlength=SIZE * SIZE)
        occupied = (counts >= MIN_POINTS).reshape(SIZE, SIZE)
        floor = np.zeros(SIZE * SIZE, bool)
        floor[flat[points[:, 2] < FLOOR]] = True
        floor = floor.reshape(SIZE, SIZE) & ~(counts > 0).reshape(SIZE, SIZE)

        # A few cm of error in the pose must not make the edge of a shelf into news.
        usual = cv2.dilate(self._usual, np.ones((5, 5), np.uint8)) > 0
        new = occupied & (self._empty >= SEEN_EMPTY) & ~usual
        self._usual[occupied & (self._empty < SEEN_EMPTY)] = 1
        # A passing robot gets only a few looks: they add up over visits, until bare floor shows.
        self._hits[new] = np.minimum(self._hits[new], 254) + 1
        self._hits[floor | usual] = 0
        self._empty[floor] = np.minimum(self._empty[floor], 254) + 1
        self._usual[floor] = 0  # it has been taken away
        # Gone once half of it shows bare floor: a cell at its edge may do so from another side.
        self._said = [(at, part) for at, part in self._said if floor[part].mean() < 0.5]

        confirmed = (self._hits >= CONFIRM).astype(np.uint8)
        found = []
        if confirmed.any():
            # One gap of a cell does not make two objects.
            joined = cv2.dilate(confirmed, np.ones((3, 3), np.uint8))
            count, labels = cv2.connectedComponents(joined)
            for label in range(1, count):
                part = (labels == label) & (confirmed > 0)
                if part.sum() < MIN_CELLS:
                    continue
                self._usual[part] = 1  # said once
                self._hits[cv2.dilate(part.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0] = 0
                # Its other cells may still be short of looks: the photo's box takes them in.
                around = cv2.dilate(part.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
                thing = points[standing & around[cells[:, 1], cells[:, 0]]]
                x, y = np.median(thing[:, :2], axis=0)
                if all(np.hypot(x - at[0], y - at[1]) > SAME_THING for at, _ in self._said):
                    found.append(Found((round(float(x), 2), round(float(y), 2)), thing))
                    self._said.append(((x, y), part))
        return found


def nearest_place(position, places: dict[str, tuple[float, float]]) -> tuple[str, float] | None:
    if not places:
        return None
    name = min(places, key=lambda n: np.hypot(*np.subtract(places[n], position)))
    return name, round(float(np.hypot(*np.subtract(places[name], position))), 1)
