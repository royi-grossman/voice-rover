"""How well a map matches the building. No ROS, so that it is tested without a simulator."""

import math

import numpy as np

from rover_benchmark import geometry
from rover_gazebo import layout as layout_lib

FREE, OCCUPIED = 25, 65  # thresholds of the occupancy grid, in percent
STEP = 0.1  # m between the sample points of the floor
ROBOT_RADIUS = 0.5  # the planner's: where the robot's centre can be


def lidar_boxes(layout: dict) -> list:
    """Everything the lidar can see that does not move."""
    return [
        box for group in ("walls", "racks", "props") for box in layout_lib.boxes(layout, group)
    ] + layout_lib.sign_boxes(layout, lidar=True)


def signed_distances(points: np.ndarray, box) -> np.ndarray:
    """Distance of every point to the outline of a box, negative inside it."""
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    local = np.abs((points - (box.x, box.y)) @ np.array([[c, -s], [s, c]]))
    over = local - (box.size_x / 2, box.size_y / 2)
    outside = np.hypot(*np.maximum(over, 0.0).T)
    return outside + np.minimum(over.max(axis=1), 0.0)


def wall_errors(points: np.ndarray, layout: dict) -> np.ndarray:
    """Distance of each mapped obstacle point (world frame) to the nearest true surface."""
    boxes = lidar_boxes(layout)
    return np.min([np.abs(signed_distances(points, box)) for box in boxes], axis=0)


def to_world(start: dict, points: np.ndarray) -> np.ndarray:
    """Map points, shape (n, 2), to world points: the inverse of geometry.to_map."""
    c, s = math.cos(start["yaw"]), math.sin(start["yaw"])
    return points @ np.array([[c, s], [-s, c]]) + (start["x"], start["y"])


def occupied_points(data: np.ndarray, resolution: float, origin: tuple) -> np.ndarray:
    """Centres of the occupied cells of a grid with shape (height, width), in the map frame."""
    rows, columns = np.nonzero(data >= OCCUPIED)
    return np.column_stack([columns + 0.5, rows + 0.5]) * resolution + origin


RIGHT, APART = 0.1, 0.15  # m off: the wall itself, and a second one beside it


def longest_double(points: np.ndarray, errors: np.ndarray) -> float:
    """The longest row of obstacle points beside a wall that is on the map where it belongs, too.

    That is a wall which two maps show in two places. One that is only out of place is an error like
    others, and a person who stood beside a wall leaves a spot, no row.
    """
    right = points[errors <= RIGHT]
    beside = [
        p
        for p, error in zip(points, errors, strict=True)
        if error > APART and np.hypot(*(right - p).T).min(initial=np.inf) <= error + RIGHT
    ]
    ghosts = {tuple(cell): p for cell, p in zip(cells_of(np.array(beside)), beside, strict=True)}
    far = set(ghosts)
    longest = 0.0
    while far:
        stack, row = [far.pop()], []
        while stack:
            i, j = stack.pop()
            row.append(ghosts[i, j])
            near = {(i + a, j + b) for a in range(-2, 3) for b in range(-2, 3)} & far
            far -= near
            stack += near
        longest = max(longest, float(np.hypot(*np.ptp(np.array(row), axis=0))))
    return longest


def cells_of(points: np.ndarray, size: float = 0.05) -> np.ndarray:
    return np.floor(points.reshape(-1, 2) / size).astype(int)


def reachable_floor(layout: dict) -> np.ndarray:
    """Points of the floor where the robot can stand, connected to its start; shape (n, 2)."""
    nx, ny = (round(size / STEP) for size in layout["size"])
    x = (np.arange(nx) + 0.5) * STEP - layout["size"][0] / 2
    y = (np.arange(ny) + 0.5) * STEP - layout["size"][1] / 2
    points = np.stack(np.meshgrid(x, y, indexing="ij"), axis=-1).reshape(-1, 2)
    solid = lidar_boxes(layout) + layout_lib.boxes(layout, "low_obstacles")
    clearance = np.min([signed_distances(points, box) for box in solid], axis=0)
    free = (clearance > ROBOT_RADIUS).reshape(nx, ny)
    start = layout["start"]
    seed = (np.abs(x - start["x"]).argmin(), np.abs(y - start["y"]).argmin())
    reached = np.zeros_like(free)
    stack = [seed]
    while stack:
        i, j = stack.pop()
        if 0 <= i < nx and 0 <= j < ny and free[i, j] and not reached[i, j]:
            reached[i, j] = True
            stack += [(i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)]
    return points[reached.reshape(-1)]


def mapped_share(data: np.ndarray, resolution: float, origin: tuple, layout: dict) -> float:
    """Share of the floor the robot can reach that its map shows as free."""
    floor = reachable_floor(layout)
    points = np.array([geometry.to_map(layout["start"], x, y)[:2] for x, y in floor])
    columns, rows = np.floor((points - origin) / resolution).astype(int).T
    height, width = data.shape
    inside = (rows >= 0) & (rows < height) & (columns >= 0) & (columns < width)
    values = data[rows[inside], columns[inside]]
    return float(np.count_nonzero((values >= 0) & (values <= FREE)) / len(floor))
