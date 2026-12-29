"""What the nodes that look at the depth camera share: poses of the camera and its points."""

from __future__ import annotations

import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage

from rover_interfaces.msg import CameraHead

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATIC = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def quaternion_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def placed(pose) -> tuple[np.ndarray, np.ndarray]:
    """Rotation and position of a geometry_msgs/Pose."""
    p, q = pose.position, pose.orientation
    return quaternion_matrix(q.x, q.y, q.z, q.w), np.array([p.x, p.y, p.z])


class Head:
    """Which pictures a node may use: none that was taken while the camera's motor turned it."""

    def __init__(self, node) -> None:
        self.state: CameraHead | None = None
        node.create_subscription(CameraHead, "camera_head/state", self.on_state, LATCHED)

    def on_state(self, msg: CameraHead) -> None:
        self.state = msg

    def still(self, stamp: float) -> bool:
        """Whether the camera had its present pose at that time, in seconds."""
        if self.state is None:
            return True  # a camera without a motor
        since = seconds(self.state.header.stamp)
        # Before a turn it was at rest, but nobody remembers for how long.
        return not self.state.moving and stamp >= since


class Mounts(Head):
    """Where the robot carries its frames, without the cost of listening to all of /tf."""

    def __init__(self, node, topic: str = "/tf_static") -> None:
        super().__init__(node)
        self.static: dict = {}
        node.create_subscription(TFMessage, topic, self.on_static, STATIC)

    def on_static(self, msg: TFMessage) -> None:
        for t in msg.transforms:
            q, p = t.transform.rotation, t.transform.translation
            self.static[t.child_frame_id] = (
                t.header.frame_id,
                quaternion_matrix(q.x, q.y, q.z, q.w),
                np.array([p.x, p.y, p.z]),
            )

    def at(self, frame: str, stamp: float) -> tuple[np.ndarray, np.ndarray] | None:
        """Rotation and position in base_footprint of a picture taken at `stamp`, None if unsure."""
        if self.state is None:
            return mount(self.static, frame)
        if not self.still(stamp):
            return None
        head = ("base_footprint", *placed(self.state.pose))
        return mount({**self.static, "camera_head_link": head}, frame)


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
