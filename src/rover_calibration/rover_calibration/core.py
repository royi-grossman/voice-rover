"""Matching two lidar scans, and what the differences to wheel odometry say about the wheels.

A pose is (x, y, yaw). The motion between two places is the second pose seen from the first.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

Pose = tuple[float, float, float]


def wrap(angle: float) -> float:
    return math.remainder(angle, math.tau)


def between(a: Pose, b: Pose) -> Pose:
    """Pose b seen from pose a."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    c, s = math.cos(a[2]), math.sin(a[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])


def compose(a: Pose, motion: Pose) -> Pose:
    c, s = math.cos(a[2]), math.sin(a[2])
    return (
        a[0] + c * motion[0] - s * motion[1],
        a[1] + s * motion[0] + c * motion[1],
        wrap(a[2] + motion[2]),
    )


def transform(points: np.ndarray, pose: Pose) -> np.ndarray:
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return points @ np.array([[c, s], [-s, c]]) + pose[:2]


SEARCH = math.radians(30)  # either side of the guess: wheels can be far off in a turn


def heading(before: np.ndarray, after: np.ndarray, guess: Pose) -> float:
    """The heading around the guess at which most points of `after` lie on `before`."""

    def hits(yaw: float) -> int:
        moved = transform(after[::3], (guess[0], guess[1], yaw))
        distance = ((moved[:, None, :] - before[None, :, :]) ** 2).sum(axis=2).min(axis=1)
        return int((distance < 0.08**2).sum())

    tried = guess[2] + np.arange(-SEARCH, SEARCH + 1e-9, math.radians(1.0))
    return float(max(tried, key=hits))


def match(before: np.ndarray, after: np.ndarray, guess: Pose, rounds: int = 40) -> Pose:
    """The motion between two scans (n, 2), each in the robot's frame, starting from `guess`.

    First the heading is searched for, within 30 degrees of the guess. Then point-to-line ICP:
    every point of the second scan is pulled onto the line through its two
    nearest points of the first. Pairs far apart (something moved) are left out.
    """
    pose = np.array((guess[0], guess[1], heading(before, after, guess)), float)
    for i in range(rounds):
        moved = transform(after, tuple(pose))
        distance = ((moved[:, None, :] - before[None, :, :]) ** 2).sum(axis=2)
        nearest = np.argpartition(distance, 2, axis=1)[:, :2]
        first, second = before[nearest[:, 0]], before[nearest[:, 1]]
        along = second - first
        length = np.hypot(*along.T)
        # A wide gate at first, a narrow one once the scans lie on each other.
        gate = max(0.05, 0.5 * 0.85**i)
        near = (distance[np.arange(len(moved)), nearest[:, 0]] < gate**2) & (length > 1e-6)
        near &= length < 0.5
        if near.sum() < 20:
            raise ValueError("the two scans have too little in common")
        normal = np.column_stack([-along[:, 1], along[:, 0]])[near] / length[near, None]
        point = moved[near]
        error = ((point - first[near]) * normal).sum(axis=1)
        arm = point - pose[:2]
        jacobian = np.column_stack([normal, normal[:, 1] * arm[:, 0] - normal[:, 0] * arm[:, 1]])
        weight = 1.0 / (1.0 + (error / 0.02) ** 2)  # outliers count little
        step = np.linalg.solve(
            (jacobian * weight[:, None]).T @ jacobian + 1e-9 * np.eye(3),
            -(jacobian * weight[:, None]).T @ error,
        )
        pose = pose + step
        if i > 10 and np.abs(step).max() < 1e-5:
            break
    return float(pose[0]), float(pose[1]), wrap(float(pose[2]))


@dataclass(frozen=True)
class Stretch:
    """One straight leg or one turn on the spot, as the wheels and as the lidar saw it."""

    wheels: Pose
    lidar: Pose


@dataclass(frozen=True)
class Errors:
    distance: float  # wheel distance / true distance
    turn: float  # wheel angle / true angle
    drift: float  # rad per metre the robot turns while the wheels say straight


def fit(stretches: Sequence[Stretch]) -> Errors:
    legs = [s for s in stretches if abs(s.wheels[0]) > 0.3]
    turns = [s for s in stretches if abs(s.wheels[2]) > 0.5 and abs(s.wheels[0]) <= 0.3]
    if not legs or not turns:
        raise ValueError("both straight legs and turns are needed")
    true_length = sum(math.hypot(*s.lidar[:2]) for s in legs)
    return Errors(
        distance=sum(math.hypot(*s.wheels[:2]) for s in legs) / true_length,
        turn=sum(abs(s.wheels[2]) for s in turns) / sum(abs(s.lidar[2]) for s in turns),
        drift=sum(wrap(s.lidar[2] - s.wheels[2]) for s in legs) / true_length,
    )


def proposal(errors: Errors, radius: float, separation: float) -> dict[str, float]:
    """Wheel sizes with which the odometry would have been right.

    Distance grows with the radius, rotation with radius over separation.
    """
    new_radius = radius / errors.distance
    return {
        "wheel_radius": new_radius,
        "wheel_separation": separation * (errors.turn / errors.distance),
        # The diameter of the right wheel over that of the left, from the drift on straight legs.
        "right_to_left_wheel": 1.0 + errors.drift * separation,
    }


def replay(samples: Sequence[tuple[float, float, float]], distance=1.0, turn=1.0) -> Pose:
    """The end pose from (dt, v, w) samples of wheel odometry, divided by the measured errors."""
    pose = (0.0, 0.0, 0.0)
    for dt, v, w in samples:
        v, w = v / distance, w / turn
        middle = pose[2] + w * dt / 2
        pose = (
            pose[0] + v * math.cos(middle) * dt,
            pose[1] + v * math.sin(middle) * dt,
            pose[2] + w * dt,
        )
    return pose[0], pose[1], wrap(pose[2])
