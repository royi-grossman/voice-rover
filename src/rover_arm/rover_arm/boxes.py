"""Finds parcels by their shape and the colour of their tape. No ROS in here.

A box is an upright cuboid of known size with tape all the way round at a known height. The colour
says where to look and which box it is; the pose is the one whose tape, projected into the picture,
fits the edges found there.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import cv2
import numpy as np

from rover_arm.vision import Upright

STARTS = np.radians((-37.5, -22.5, -7.5, 7.5, 22.5, 37.5))  # a box looks alike every quarter turn
ROUNDS = 8
SAMPLES = 14  # per edge
STEP = 0.5  # pixels between two samples across an edge
MISSING = 3.0  # pixels of error that an outline without any edges is worth
MIN_WIDTH, MIN_HEIGHT = 8, 4  # pixels of tape


@dataclass(frozen=True)
class Parcel:
    """What all boxes have in common, in metres."""

    side: float  # of the square footprint
    height: float
    band: tuple[float, float]  # lower and upper edge of the tape above the underside


@dataclass(frozen=True)
class Camera:
    """A pinhole camera and where it is in a frame whose z axis points up."""

    matrix: np.ndarray
    rotation: np.ndarray
    translation: np.ndarray

    def project(self, points: np.ndarray) -> np.ndarray:
        seen = (points - self.translation) @ self.rotation @ self.matrix.T
        return seen[..., :2] / np.maximum(seen[..., 2:], 1e-3)

    def ray(self, u: float, v: float) -> np.ndarray:
        """The direction a pixel looks in, one metre deep."""
        return self.rotation @ np.linalg.solve(self.matrix, (u, v, 1.0))


@dataclass(frozen=True)
class Found:
    box: Upright  # the middle of the underside, and the direction of one of the sides
    error: float  # pixels between the edges in the picture and those of the box, mean
    support: float  # share of the edges that were found


def tape_mask(hsv: np.ndarray, hue: float, spread: float = 14.0) -> np.ndarray:
    """Where the picture has the colour of a tape. `hue` in degrees."""
    away = np.abs((hsv[..., 0].astype(np.int16) * 2 - round(hue) + 180) % 360 - 180)
    return ((away < spread) & (hsv[..., 1] > 110) & (hsv[..., 2] > 25)).astype(np.uint8)


def patches(mask: np.ndarray) -> list[tuple[int, int, int, int]]:
    """Left, top, width, height of everything large enough to be tape, the largest first."""
    _, _, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    large = [s for s in stats[1:] if s[2] >= MIN_WIDTH and s[3] >= MIN_HEIGHT]
    return [tuple(int(v) for v in s[:4]) for s in sorted(large, key=lambda s: -s[4])]


def _facing(pose: np.ndarray, parcel: Parcel, eye: np.ndarray) -> list[bool]:
    """Which of the four sides can be seen from `eye`."""
    turns = pose[3] + np.arange(4) * math.pi / 2
    ahead = (eye[0] - pose[0]) * np.cos(turns) + (eye[1] - pose[1]) * np.sin(turns)
    return (ahead > parcel.side / 2).tolist()


def _edges(pose: np.ndarray, parcel: Parcel, facing: list[bool]) -> np.ndarray:
    """The outline of the tape on the sides that are seen: segments (N x 2 ends x xyz)."""
    x, y, z, yaw = pose
    turns = yaw + np.arange(4) * math.pi / 2
    out = np.column_stack((np.cos(turns), np.sin(turns)))
    h = parcel.side / 2
    # corner i lies between side i and side i + 1
    corners = np.array((x, y)) + h * (out + np.roll(out, -1, axis=0))
    low, high = z + parcel.band[0], z + parcel.band[1]
    result = []
    for i in range(4):
        if not facing[i]:
            continue
        a, b = corners[i - 1], corners[i]
        result += [((*a, low), (*b, low)), ((*b, high), (*a, high))]
        if not facing[i - 1]:
            result.append(((*a, high), (*a, low)))
        if not facing[(i + 1) % 4]:
            result.append(((*b, low), (*b, high)))
    return np.array(result)


def _sampled(pose, parcel: Parcel, camera: Camera, facing) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Points along the projected outline, the directions out of the tape, and the length of
    outline each point stands for: a side seen edge-on says next to nothing.
    """
    ends = camera.project(_edges(pose, parcel, facing))
    along = (np.arange(SAMPLES) + 0.5) / SAMPLES
    points = ends[:, :1] + along[None, :, None] * (ends[:, 1:] - ends[:, :1])
    way = ends[:, 1] - ends[:, 0]
    length = np.maximum(np.linalg.norm(way, axis=1), 1e-6)
    outward = np.column_stack((-way[:, 1], way[:, 0])) / length[:, None]  # they run round the tape
    return (
        points.reshape(-1, 2),
        np.repeat(outward, SAMPLES, axis=0),
        np.repeat(length / SAMPLES, SAMPLES),
    )


def _offsets(picture: np.ndarray, points, outward, reach: float) -> np.ndarray:
    """How far outside each point the edge of the tape is, in pixels. NaN where there is none.

    The fourth channel of the picture says where the tape is: other edges are near, such as that of
    the lid.
    """
    steps = np.arange(-reach, reach + STEP / 2, STEP)
    # The camera matrix counts from the corner of the first pixel, OpenCV from its middle.
    where = (points[:, None] + steps[None, :, None] * outward[:, None] - 0.5).astype(np.float32)
    rows = cv2.remap(
        picture, where[..., 0], where[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE
    )
    is_tape, rows = rows[..., 3], rows[..., :3]
    ends_there = (is_tape[:, :2].mean(axis=1) > 0.5) & (is_tape[:, -2:].mean(axis=1) < 0.5)
    tape, beyond = rows[:, :2].mean(axis=1), rows[:, -2:].mean(axis=1)
    contrast = tape - beyond
    strength = (contrast**2).sum(axis=1)
    share = ((rows - beyond[:, None]) * contrast[:, None]).sum(axis=2) / np.maximum(strength, 1)[
        :, None
    ]
    edge = steps[0] + STEP * (np.clip(share, 0, 1).sum(axis=1) - 0.5)
    h, w = picture.shape[:2]
    inside = ((points > 1) & (points < (w - 2, h - 2))).all(axis=1)
    return np.where((strength > 25**2) & inside & ends_there, edge, np.nan)


def _refine(picture, pose, parcel: Parcel, camera: Camera, reach: float):
    """Moves the box until its tape lies on the edges in the picture."""
    offsets = np.array([np.nan])
    for n in range(ROUNDS):
        facing = _facing(pose, parcel, camera.translation)
        if not any(facing):
            return None
        points, outward, length = _sampled(pose, parcel, camera, facing)
        offsets = _offsets(picture, points, outward, reach if n < ROUNDS // 2 else reach * 0.6)
        good = np.isfinite(offsets)
        if good.sum() < 2 * SAMPLES:
            return None
        rows = []
        for i, d in enumerate((0.001, 0.001, 0.001, 0.005)):
            moved = np.array(pose)
            moved[i] += d
            shifted, *_ = _sampled(moved, parcel, camera, facing)
            rows.append(((shifted - points) * outward).sum(axis=1) / d)
        slopes = np.array(rows).T[good]
        wanted = offsets[good]
        spread = max(0.3, 1.5 * float(np.median(np.abs(wanted))))
        weight = length[good] / (1 + (wanted / spread) ** 2)
        normal = slopes.T @ (slopes * weight[:, None]) + np.diag((1.0, 1.0, 1.0, 0.1))
        change = np.linalg.solve(normal, slopes.T @ (weight * wanted))
        change = np.clip(change, -0.1, 0.1)
        pose = pose + change
    good = np.isfinite(offsets)
    error = float(np.average(np.abs(offsets[good]), weights=length[good]))
    return pose, error, float(length[good].sum() / length.sum())


def _start(patch, turn: float, parcel: Parcel, camera: Camera) -> np.ndarray:
    """Where a box turned by `turn` has to be for its tape to cover the patch."""
    left, top, width, height = patch
    ray = camera.ray(left + width / 2, top + height / 2)
    # The corner nearest to the camera reaches furthest up in the picture, or down if seen from
    # above. The far ends of the sides depend much on the turn.
    end = 0 if ray[2] > 0 else 1
    wanted = np.array((left + width / 2, top + end * height))
    level = parcel.band[1 - end]
    towards = math.atan2(-ray[1], -ray[0])  # from the box to the camera
    deep, aim = parcel.side * camera.matrix[0, 0] / width + parcel.side / 2, wanted
    for _ in range(4):
        x, y, z = camera.translation + camera.ray(*aim) * deep
        pose = np.array((x, y, z - level, towards + turn))
        facing = _facing(pose, parcel, camera.translation)
        ends = camera.project(_edges(pose, parcel, facing)).reshape(-1, 2)
        low, high = ends.min(axis=0), ends.max(axis=0)
        deep *= (high[0] - low[0]) / width
        aim = aim + wanted - ((low[0] + high[0]) / 2, (low, high)[end][1])
    return pose


def fit(picture: np.ndarray, patch, parcel: Parcel, camera: Camera) -> Found | None:
    """The pose of the box whose tape is the `patch` of the picture. None if nothing fits.

    `picture`: red, green, blue and the mask of the tape, float32.
    """
    reach = float(np.clip(0.4 * patch[3], 2.0, 5.0))
    best, least = None, math.inf
    for turn in STARTS:
        pose = _start(patch, turn, parcel, camera)
        result = _refine(picture, pose, parcel, camera, reach)
        if result and (cost := result[1] + MISSING * (1 - result[2])) < least:
            best, least = result, cost
    if best is None:
        return None
    (x, y, z, yaw), error, support = best
    return Found(Upright(float(x), float(y), float(z), float(yaw)), error, support)


def find(
    picture: np.ndarray, hues: Sequence[float], parcel: Parcel, camera: Camera
) -> list[list[Found]]:
    """All candidates in an RGB picture, one list for each hue."""
    hsv = cv2.cvtColor(picture, cv2.COLOR_RGB2HSV)
    result = []
    for hue in hues:
        mask = tape_mask(hsv, hue)
        layers = np.dstack((picture, mask)).astype(np.float32)
        found = (fit(layers, spot, parcel, camera) for spot in patches(mask)[:4])
        result.append([f for f in found if f])
    return result
