"""What changed between two visits of the same spot.

A point the depth camera sees now is new if, on the last visit, the camera looked straight through
where it is and saw something farther behind. The same test the other way round finds what has
gone. Where either visit saw nothing, nothing is claimed.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

WIDTH, HEIGHT = 160, 100  # of the depth image the reference view is turned into
RANGE = 4.0  # m from the camera; farther off the depth is too coarse
LOWEST, HIGHEST = 0.06, 1.8  # m above the floor
MARGIN = 0.3  # m the earlier view must have seen past a point
NEAR_PERSON = 0.7  # m around a tracked person that is ignored
MIN_POINTS = 25  # of a change
MIN_SIZE = 0.12  # m, its largest extent
# Nav2 may leave the robot 0.2 m and 17 degrees off, either way. The test is geometric: fine.
SAME_PLACE, SAME_HEADING = 0.6, math.radians(40)


@dataclass(frozen=True)
class View:
    """One visit: the photo, what the depth camera saw, and where the robot stood."""

    image: np.ndarray  # BGR
    points: np.ndarray  # (n, 3) in the map frame
    rotation: np.ndarray  # camera optical axes to map
    position: np.ndarray  # of the camera in the map
    intrinsics: tuple[float, float, float, float]  # fx, fy, cx, cy of `image`
    heading: float  # of the robot

    def project(self, points: np.ndarray, width: int, height: int):
        """Pixels (u, v) in an image of this size, and depth, of map points."""
        fx, fy, cx, cy = self.intrinsics
        x, y, z = ((points - self.position) @ self.rotation).T
        safe = np.where(z > 0.05, z, np.inf)
        u = (fx * x / safe + cx) * width / self.image.shape[1]
        v = (fy * y / safe + cy) * height / self.image.shape[0]
        inside = (z > 0.05) & (u >= 0) & (u < width - 0.5) & (v >= 0) & (v < height - 0.5)
        return u, v, z, inside

    def nearest_depth(self) -> np.ndarray:
        """For every pixel the nearest depth seen around it; inf where nothing was seen."""
        u, v, z, inside = self.project(self.points, WIDTH, HEIGHT)
        depth = np.full((HEIGHT, WIDTH), 1e9, np.float32)
        at = (v[inside].astype(int), u[inside].astype(int))
        np.minimum.at(depth, at, z[inside].astype(np.float32))
        # Bridges the gaps between points, and forgives a pose that is a few pixels off.
        depth = cv2.erode(depth, np.ones((7, 7), np.uint8))
        return np.where(depth < 1e8, depth, np.inf)


@dataclass(frozen=True)
class Change:
    box: tuple[int, int, int, int]  # x, y, width, height in the photo
    position: tuple[float, float]  # in the map


def comparable(old: View, new: View) -> bool:
    turned = math.remainder(new.heading - old.heading, math.tau)
    apart = np.hypot(*(new.position - old.position)[:2])
    return apart <= SAME_PLACE and abs(turned) <= SAME_HEADING


def appeared(old: View, new: View, people: np.ndarray | None = None) -> list[Change]:
    """What `new` sees and `old` saw past. Swap them for what has gone."""
    points = new.points
    u, v, z, inside = new.project(points, new.image.shape[1], new.image.shape[0])
    inside &= (z < RANGE) & (points[:, 2] > LOWEST) & (points[:, 2] < HIGHEST)
    if people is not None:
        for x, y in people:
            inside &= np.hypot(points[:, 0] - x, points[:, 1] - y) > NEAR_PERSON
    ou, ov, oz, seen = old.project(points, WIDTH, HEIGHT)
    reference = old.nearest_depth()
    there = np.full(len(points), np.inf)
    there[seen] = reference[ov[seen].astype(int), ou[seen].astype(int)]
    changed = inside & np.isfinite(there) & (there > oz + MARGIN)

    # Neighbouring changed pixels make one object.
    mask = np.zeros(new.image.shape[:2], np.uint8)
    columns, rows = u[changed].astype(int), v[changed].astype(int)
    mask[rows, columns] = 1
    size = max(3, new.image.shape[1] // 40)
    mask = cv2.dilate(mask, np.ones((size, size), np.uint8))
    count, labels = cv2.connectedComponents(mask)
    of_point = labels[rows, columns]
    changes = []
    for label in range(1, count):
        mine = of_point == label
        cluster = points[changed][mine]
        if len(cluster) < MIN_POINTS or np.ptp(cluster, axis=0).max() < MIN_SIZE:
            continue
        # A sliver is the edge of something seen from a slightly different pose.
        if min(np.ptp(columns[mine]), np.ptp(rows[mine])) < new.image.shape[1] // 32:
            continue
        # The test misses the foot of an object, with the floor right behind it: box all of
        # what stands where the change is.
        whole = inside & standing_on(points, cluster)
        x, y = int(u[whole].min()), int(v[whole].min())
        box = (x, y, int(u[whole].max()) - x + 1, int(v[whole].max()) - y + 1)
        centre = np.median(cluster[:, :2], axis=0)
        changes.append(Change(box, (round(float(centre[0]), 2), round(float(centre[1]), 2))))
    return changes


def standing_on(points: np.ndarray, cluster: np.ndarray, cell: float = 0.08) -> np.ndarray:
    """Which points lie in the same cells of floor as the cluster's, and not above it."""
    taken = {(int(x), int(y)) for x, y in np.floor(cluster[:, :2] / cell)}
    there = [(int(x), int(y)) in taken for x, y in np.floor(points[:, :2] / cell)]
    return np.array(there) & (points[:, 2] <= cluster[:, 2].max() + cell)


NEW_COLOUR, GONE_COLOUR = (40, 40, 230), (0, 165, 255)  # BGR: red, orange


def comparison(old: View, new: View, new_things: list[Change], gone: list[Change]) -> np.ndarray:
    """Last visit and this one side by side, what has gone and what is new boxed."""
    halves = []
    for view, changes, colour, title in (
        (old, gone, GONE_COLOUR, "last visit"),
        (new, new_things, NEW_COLOUR, "now"),
    ):
        image = view.image.copy()
        for change in changes:
            x, y, w, h = change.box
            cv2.rectangle(image, (x, y), (x + w, y + h), colour, 3)
        cv2.putText(image, title, (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 4)
        cv2.putText(image, title, (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
        halves.append(image)
    gap = np.full((halves[0].shape[0], 6, 3), 255, np.uint8)
    return np.hstack([halves[0], gap, halves[1]])


class Arrivals:
    """Tells from the mission's status when the robot has reached a place it was driving to."""

    REACH = 0.8  # m from the place's pose

    def __init__(self, navigating: int, succeeded: int) -> None:
        self._navigating, self._succeeded = navigating, succeeded
        self._driving_to: str | None = None

    def on_status(
        self, state: int, place: str, robot: tuple[float, float] | None, places: dict
    ) -> str | None:
        """The place just reached, or None."""
        was = self._driving_to
        self._driving_to = place if state == self._navigating else None
        if was is None or (state == self._navigating and place == was):
            return None
        if state not in (self._navigating, self._succeeded):
            return None  # paused, stopped or failed: not an arrival
        if robot is None or was not in places:
            return None
        return was if math.dist(robot, places[was]) <= self.REACH else None
