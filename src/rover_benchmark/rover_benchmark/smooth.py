"""How calmly a path was driven. No ROS in here."""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np

STEP = 0.1  # m between the headings compared
WIGGLE = math.radians(1.5)  # per step; less counts as straight


def length(path: np.ndarray) -> float:
    return float(np.hypot(*np.diff(path, axis=0).T).sum()) if len(path) > 1 else 0.0


def resample(path: np.ndarray, step: float = STEP) -> np.ndarray:
    """Points every `step` metres along the path."""
    if len(path) < 2:
        return path
    along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(path, axis=0).T))])
    keep = np.concatenate([[True], np.diff(along) > 0])
    at = np.arange(0.0, along[-1], step)
    return np.column_stack(
        [np.interp(at, along[keep], path[keep, 0]), np.interp(at, along[keep], path[keep, 1])]
    )


def turning(path: np.ndarray) -> tuple[float, float]:
    """Per metre driven: how often the path changes from bending one way to bending the other,
    and the degrees it turns altogether."""
    points = resample(path)
    if len(points) < 3:
        return 0.0, 0.0
    steps = np.diff(points, axis=0)
    heading = np.arctan2(steps[:, 1], steps[:, 0])
    bends = np.angle(np.exp(1j * np.diff(heading)))
    signs = [math.copysign(1, b) for b in bends if abs(b) > WIGGLE]
    changes = sum(a != b for a, b in zip(signs, signs[1:], strict=False))
    metres = length(points)
    return changes / metres, math.degrees(float(np.abs(bends).sum())) / metres


def offset(point: Sequence[float], path: np.ndarray) -> float:
    """Distance from a point to a path, between its corners as well."""
    if len(path) < 2:
        return float(np.hypot(*(path[0] - point))) if len(path) else math.inf
    a, b = path[:-1], path[1:]
    ab = b - a
    squared = np.maximum((ab**2).sum(axis=1), 1e-12)
    share = np.clip(((point - a) * ab).sum(axis=1) / squared, 0.0, 1.0)
    return float(np.hypot(*(a + share[:, None] * ab - point).T).min())
