"""Where a detected person stands, from the range measurements that fall into their box.

A box also contains what is behind the person, between their legs and beside their head, so the
mean distance would be wrong. The person is the nearest group of points that makes up a good part
of the box.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from rover_people.detector import Box

BODY = 0.5  # m along the line of sight that belong to one person, a stride included
SHARE = 0.4  # of the largest group: a nearer one with fewer points is an edge of something else
SURFACE = 0.1  # m from the visible surface to the axis of the body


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


def locate(
    box: Box, points: np.ndarray, camera: Camera, source: Source, floor: float = 0.1
) -> tuple[float, float] | None:
    """Position on the floor in the map, None if too few points show the person."""
    if not len(points):
        return None
    u, v, z = camera.project(points)
    half = source.width * (box.right - box.left) / 2
    height = box.bottom - box.top
    inside = (
        (z > 0.0)
        & (np.abs(u - (box.left + box.right) / 2) <= half)
        & (v >= box.top + source.top * height)
        & (v <= box.top + source.bottom * height)
        & (points[:, 2] > floor)
    )
    flat = points[inside, :2] - camera.position[:2]
    ranges = np.hypot(flat[:, 0], flat[:, 1])
    group = nearest_group(ranges, source.min_points)
    if group is None:
        return None
    centre = np.median(flat[group], axis=0)
    distance = float(np.hypot(*centre))
    x, y = camera.position[:2] + centre * (1.0 + SURFACE / max(distance, SURFACE))
    return float(x), float(y)
