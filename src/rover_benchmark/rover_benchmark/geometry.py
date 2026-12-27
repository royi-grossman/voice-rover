"""Clearance between the robot's footprint and the true obstacles."""

import math

import numpy as np

# Outline of the robot including its wheels, in the base_footprint frame.
HALF_LENGTH = 0.285
HALF_WIDTH = 0.23


def footprint_points(x: float, y: float, yaw: float, spacing: float = 0.02) -> np.ndarray:
    """Points along the outline of the robot at the given pose, shape (n, 2)."""
    xs = np.arange(-HALF_LENGTH, HALF_LENGTH + 1e-9, spacing)
    ys = np.arange(-HALF_WIDTH, HALF_WIDTH + 1e-9, spacing)
    outline = np.concatenate(
        [
            np.column_stack([xs, np.full_like(xs, HALF_WIDTH)]),
            np.column_stack([xs, np.full_like(xs, -HALF_WIDTH)]),
            np.column_stack([np.full_like(ys, HALF_LENGTH), ys]),
            np.column_stack([np.full_like(ys, -HALF_LENGTH), ys]),
        ]
    )
    c, s = math.cos(yaw), math.sin(yaw)
    return outline @ np.array([[c, s], [-s, c]]) + (x, y)


def box_clearance(points: np.ndarray, box) -> float:
    """Smallest distance from the outline to a layout box, 0 when they touch."""
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    local = (points - (box.x, box.y)) @ np.array([[c, -s], [s, c]])
    outside = np.maximum(np.abs(local) - (box.size_x / 2, box.size_y / 2), 0.0)
    return float(np.hypot(outside[:, 0], outside[:, 1]).min())


def disc_clearance(points: np.ndarray, x: float, y: float, radius: float) -> float:
    distances = np.hypot(points[:, 0] - x, points[:, 1] - y)
    return float(max(distances.min() - radius, 0.0))


def to_map(start: dict, x: float, y: float, yaw: float = 0.0) -> tuple[float, float, float]:
    """World pose to map pose: SLAM puts the map origin where the robot was switched on."""
    c, s = math.cos(start["yaw"]), math.sin(start["yaw"])
    dx, dy = x - start["x"], y - start["y"]
    return c * dx + s * dy, -s * dx + c * dy, yaw - start["yaw"]


def to_world(start: dict, x: float, y: float) -> tuple[float, float]:
    """Map position to world position, the inverse of to_map."""
    c, s = math.cos(start["yaw"]), math.sin(start["yaw"])
    return start["x"] + c * x - s * y, start["y"] + s * x + c * y
