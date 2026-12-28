"""Where a detected person stands, from the range measurements that fall into their box.

A box also contains what is behind the person, between their legs and beside their head, so the
mean distance would be wrong. The person is the nearest group of points that makes up a good part
of the box.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from rover_people.detector import Box

BODY = 0.5  # m along the line of sight that belong to one person, a stride included
SHARE = 0.4  # of the largest group: a nearer one with fewer points is an edge of something else
GIRTH = 0.45  # m around a person within which points are theirs
TALL = 2.4  # m: whatever is so far away that the box would be taller is not the person
SURFACE = 0.1  # m from the visible surface to the axis of the body
HEAD = 1.1  # m above the floor: whoever stands or walks reaches higher, crates under a shelf do not
CUT = 3.0  # pixels: a box that begins this near to the upper edge of the picture goes on above it


@dataclass(frozen=True)
class Camera:
    """A pinhole camera without distortion, with its pose in the map (optical axes)."""

    fx: float
    fy: float
    cx: float
    cy: float
    rotation: np.ndarray
    position: np.ndarray

    def project(self, points: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Pixels (u, v) and depth of map points, shape (n, 3)."""
        x, y, z = ((points - self.position) @ self.rotation).T
        safe = np.where(z > 1e-3, z, np.inf)
        return self.fx * x / safe + self.cx, self.fy * y / safe + self.cy, z

    def height(self, u: float, v: float, spot: Sequence[float]) -> float:
        """Above the floor, of what is seen in that pixel as far away as `spot` on the floor."""
        ray = self.rotation @ np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])
        away = np.hypot(spot[0] - self.position[0], spot[1] - self.position[1])
        return float(self.position[2] + ray[2] * away / max(np.hypot(ray[0], ray[1]), 1e-6))


@dataclass(frozen=True)
class Source:
    """What a sensor's points are worth. The lidar is a slice: it hits legs below the box's middle
    and only a few times."""

    min_points: int
    width: float  # the part of the box looked at, around its centre
    top: float
    bottom: float


DEPTH = Source(min_points=12, width=0.5, top=0.1, bottom=0.8)
LIDAR = Source(min_points=2, width=0.8, top=-np.inf, bottom=np.inf)


def nearest_group(ranges: np.ndarray, min_points: int) -> np.ndarray | None:
    """Mask of the nearest group of ranges that is large enough to be the person."""
    if ranges.size < min_points:
        return None
    ordered = np.sort(ranges)
    counts = np.searchsorted(ordered, ordered + BODY, side="right") - np.arange(ordered.size)
    enough = counts >= max(min_points, SHARE * counts.max())
    if not enough.any():
        return None
    start = ordered[int(np.argmax(enough))]
    return (ranges >= start) & (ranges <= start + BODY)


def locate_all(
    boxes: Sequence[Box], depth: np.ndarray, legs: np.ndarray, camera: Camera
) -> list[tuple[Box, tuple[float, float]]]:
    """The boxes whose person could be placed, with the position on the floor in the map.

    Nearest first (their feet are lowest in the image), so that somebody who is half hidden is not
    placed where the person in front of them stands.
    """
    found = []
    for box in sorted(boxes, key=lambda b: -b.bottom):
        before = [spot for _, spot in found]
        # The lidar steps in where the depth camera does not reach: beyond 5 m, and at the sides,
        # where the colour camera sees 15 degrees more.
        spot = locate(box, depth, camera, DEPTH, before) or locate(box, legs, camera, LIDAR, before)
        if spot and (box.top <= CUT or top_of(box, spot, camera) >= HEAD):
            found.append((box, spot))
    return found


def top_of(box: Box, spot: tuple[float, float], camera: Camera) -> float:
    """How high above the floor the box ends. From the mast the network sees people in stacks of
    coloured crates, with a score as good as that of somebody half hidden."""
    return camera.height((box.left + box.right) / 2, box.top, spot)


def locate(
    box: Box,
    points: np.ndarray,
    camera: Camera,
    source: Source,
    before: Sequence[tuple[float, float]] = (),
    floor: float = 0.1,
) -> tuple[float, float] | None:
    """Position on the floor in the map, None if too few points show the person.

    `before` are the positions of people nearer to the camera, whose points do not count.
    """
    if not len(points):
        return None
    u, v, z = camera.project(points)
    half = source.width * (box.right - box.left) / 2
    height = box.bottom - box.top
    inside = (
        (z > 0.0)
        & (z * height <= TALL * camera.fy)
        & (np.abs(u - (box.left + box.right) / 2) <= half)
        & (v >= box.top + source.top * height)
        & (v <= box.top + source.bottom * height)
        & (points[:, 2] > floor)
    )
    seen = points[inside, :2]
    if len(before) and len(seen):
        gaps = np.linalg.norm(seen[:, None] - np.asarray(before)[None], axis=2).min(axis=1)
        theirs = gaps < GIRTH
        if theirs.mean() > 0.5:
            return None  # too little is left that could be this person
        seen = seen[~theirs]
    flat = seen - camera.position[:2]
    ranges = np.hypot(flat[:, 0], flat[:, 1])
    group = nearest_group(ranges, source.min_points)
    if group is None:
        return None
    centre = np.median(flat[group], axis=0)
    distance = float(np.hypot(*centre))
    x, y = camera.position[:2] + centre * (1.0 + SURFACE / max(distance, SURFACE))
    return float(x), float(y)
