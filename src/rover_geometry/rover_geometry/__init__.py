"""What the nodes that look at the depth camera share: poses of the camera and its points."""

from __future__ import annotations

import numpy as np
from sensor_msgs.msg import PointCloud2


def quaternion_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def mount(static: dict, frame: str) -> tuple[np.ndarray, np.ndarray] | None:
    """Rotation and position of a fixed frame of the robot, seen from base_footprint.

    `static` maps a frame to its parent, rotation and position, as /tf_static gives them.
    """
    rotation, position = np.eye(3), np.zeros(3)
    while frame != "base_footprint":
        if frame not in static:
            return None
        frame, turn, shift = static[frame]
        rotation, position = turn @ rotation, turn @ position + shift
    return rotation, position


def cloud_xyz(msg: PointCloud2) -> np.ndarray:
    """The finite points of a cloud, (n, 3)."""
    offsets = {f.name: f.offset for f in msg.fields}
    dtype = np.dtype(
        {
            "names": ["x", "y", "z"],
            "formats": ["<f4"] * 3,
            "offsets": [offsets[axis] for axis in "xyz"],
            "itemsize": msg.point_step,
        }
    )
    data = np.frombuffer(msg.data, dtype)
    points = np.column_stack([data["x"], data["y"], data["z"]]).astype(float)
    return points[np.isfinite(points).all(axis=1)]
