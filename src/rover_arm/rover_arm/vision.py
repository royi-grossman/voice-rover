"""Where boxes and tables are, from the corners of their AprilTags. No ROS in here."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class Upright:
    """Something standing upright: a point and the horizontal direction its face looks in."""

    x: float
    y: float
    z: float
    yaw: float


def matrix(q) -> np.ndarray:
    """The rotation matrix of a quaternion message."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def tag_poses(corners, matrix: np.ndarray, size: float) -> list[tuple[np.ndarray, np.ndarray]]:
    """Both poses that fit a square tag, as (centre, normal towards the camera), camera frame.

    `corners` as apriltag gives them: counter-clockwise from the lower left.
    """
    h = size / 2
    # y points down as in the camera, so that rotations stay small: OpenCV's IPPE solver returned
    # wrong ones near half a turn.
    model = np.array([[-h, -h, 0], [h, -h, 0], [h, h, 0], [-h, h, 0]], dtype=np.float64)
    pixels = np.array(corners, dtype=np.float64)[::-1].reshape(4, 1, 2).copy()
    found = cv2.solvePnPGeneric(model, pixels, matrix, None, flags=cv2.SOLVEPNP_IPPE)
    poses = []
    for rvec, tvec in zip(found[1], found[2], strict=True):
        normal = cv2.Rodrigues(rvec)[0][:, 2]
        centre = tvec.reshape(3)
        poses.append((centre, normal if normal @ centre < 0 else -normal))
    return poses


def upright(poses, rotation: np.ndarray, translation: np.ndarray, max_tilt=0.35) -> Upright | None:
    """The candidate that stands upright in a frame whose z axis points up.

    A small tag seen from afar has two plausible poses, mirrored about the line of sight. Boxes and
    tables stand on their undersides, which tells the two apart in most views.
    """
    best = min(poses, key=lambda p: abs(float((rotation @ p[1])[2])))
    x, y, z = rotation @ best[0] + translation
    n = rotation @ best[1]
    if abs(n[2]) > math.sin(max_tilt):
        return None
    return Upright(float(x), float(y), float(z), math.atan2(n[1], n[0]))


def fallen(corners) -> bool:
    """Whether the print is turned in the picture of a level camera: the box lies on its side."""
    points = np.array(corners, dtype=float)
    up = points[2:].sum(axis=0) - points[:2].sum(axis=0)
    return -up[1] < 0.7 * float(np.hypot(*up))


def combine(sightings: Sequence[Upright]) -> Upright:
    """The median position and the mean direction of several looks at the same tag."""
    x, y, z = (float(np.median([getattr(s, a) for s in sightings])) for a in "xyz")
    yaw = math.atan2(
        sum(math.sin(s.yaw) for s in sightings), sum(math.cos(s.yaw) for s in sightings)
    )
    return Upright(x, y, z, yaw)


def combine_boxes(middles: Sequence[Upright]) -> Upright:
    """Like combine() for the middle of a box, whose sides all carry the same tag.

    From a corner two sides are seen. Their directions differ by a quarter turn, which for a box is
    no difference: the mean is taken of four times the angle.
    """
    middle = combine(middles)
    turned = math.atan2(
        sum(math.sin(4 * m.yaw) for m in middles), sum(math.cos(4 * m.yaw) for m in middles)
    )
    return Upright(middle.x, middle.y, middle.z, turned / 4)


def behind(face: Upright, distance: float) -> Upright:
    """The point `distance` behind a face, such as the middle of the box that carries the tag."""
    return Upright(
        face.x - distance * math.cos(face.yaw), face.y - distance * math.sin(face.yaw), face.z,
        face.yaw,
    )  # fmt: skip


def occupied(points: np.ndarray, x: float, y: float, radius: float, low=0.03, high=0.6) -> bool:
    """Whether a cloud (N x 3, z up from the floor) has something standing at a spot."""
    near = np.hypot(points[:, 0] - x, points[:, 1] - y) < radius
    return int(np.count_nonzero(near & (points[:, 2] > low) & (points[:, 2] < high))) >= 4
