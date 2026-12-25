"""Watches the floor while the robot drives and reports things that were not there before.

Five times a second /people/tracks carries the time of a camera image and the robot's pose then.
Every second message the depth cloud of that moment is looked at; see core.py for the rule.
"""

from __future__ import annotations

import base64
import json
from collections import deque
from datetime import datetime

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, CompressedImage, PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from rover_interfaces.msg import PersonArray, PlaceArray
from rover_lookout import core

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
STATIC = QoSProfile(
    depth=20,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def quaternion_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def mount(static: dict, frame: str) -> tuple[np.ndarray, np.ndarray] | None:
    """Rotation and position of a fixed frame of the robot, seen from base_footprint."""
    rotation, position = np.eye(3), np.zeros(3)
    while frame != "base_footprint":
        if frame not in static:
            return None
        frame, turn, shift = static[frame]
        rotation, position = turn @ rotation, turn @ position + shift
    return rotation, position


def cloud_xyz(msg: PointCloud2) -> np.ndarray:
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


def stamp_of(raw: bytes) -> float:
    """The stamp of a serialized message that begins with a header."""
    order = "little" if raw[1] == 1 else "big"
    return int.from_bytes(raw[4:8], order, signed=True) + int.from_bytes(raw[8:12], order) * 1e-9


def nearest(messages, stamp: float, within: float = 0.15) -> bytes | None:
    best = min(messages, key=lambda raw: abs(stamp_of(raw) - stamp), default=None)
    return best if best is not None and abs(stamp_of(best) - stamp) <= within else None


class Lookout(Node):
    KEEP = 10  # reports on the console

    def __init__(self, **kwargs) -> None:
        super().__init__("lookout", **kwargs)
        self._floor = core.Floor()
        self._static: dict = {}
        self._places: dict[str, tuple[float, float]] = {}
        self._intrinsics: tuple | None = None
        self._images: deque[bytes] = deque(maxlen=12)
        self._clouds: deque[bytes] = deque(maxlen=12)
        self._things: list[dict] = []
        self._turn = 0
        self._publisher = self.create_publisher(String, "lookout/report", LATCHED)
        self._say = self.create_publisher(String, "voice/say", 10)
        self.create_subscription(TFMessage, "/tf_static", self._on_static, STATIC)
        self.create_subscription(PlaceArray, "places", self._on_places, LATCHED)
        self.create_subscription(CameraInfo, "camera/camera_info", self._on_info, 1)
        # Kept as bytes and decoded only when looked at.
        for kind, topic, queue in (
            (CompressedImage, "camera/image_raw/compressed", self._images),
            (PointCloud2, "camera/points", self._clouds),
        ):
            self.create_subscription(
                kind,
                topic,
                lambda raw, queue=queue: queue.append(raw),
                qos_profile_sensor_data,
                raw=True,
            )
        self.create_subscription(PersonArray, "people/tracks", self._on_people, 10)

    def _on_static(self, msg: TFMessage) -> None:
        for t in msg.transforms:
            q, p = t.transform.rotation, t.transform.translation
            self._static[t.child_frame_id] = (
                t.header.frame_id,
                quaternion_matrix(q.x, q.y, q.z, q.w),
                np.array([p.x, p.y, p.z]),
            )

    def _on_places(self, msg: PlaceArray) -> None:
        self._places = {p.name: (p.pose.position.x, p.pose.position.y) for p in msg.places}

    def _on_info(self, msg: CameraInfo) -> None:
        self._intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def _on_people(self, msg: PersonArray) -> None:
        self._turn += 1
        if self._turn % 2:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        raw = nearest(self._clouds, stamp)
        if raw is None:
            return
        cloud = deserialize_message(raw, PointCloud2)
        depth = mount(self._static, cloud.header.frame_id)
        camera = mount(self._static, "camera_optical_frame")
        if depth is None or camera is None:
            return
        at, q = msg.robot.position, msg.robot.orientation
        turn = quaternion_matrix(q.x, q.y, q.z, q.w)
        shift = np.array([at.x, at.y, 0.0])
        points = (cloud_xyz(cloud) @ depth[0].T + depth[1]) @ turn.T + shift
        people = [(p.pose.pose.position.x, p.pose.pose.position.y) for p in msg.people]
        eye = turn @ camera[1] + shift
        for found in self._floor.look(points, eye, np.array(people) if people else None):
            self._report(found, stamp, turn @ camera[0], eye)

    def _report(self, found: core.Found, stamp: float, rotation, position) -> None:
        near = core.nearest_place(found.position, self._places)
        where = f" near {near[0]}" if near else ""
        entry = {
            "id": len(self._things) + 1,
            "time": datetime.now().isoformat("T", "seconds"),
            "x": found.position[0],
            "y": found.position[1],
            "place": near[0] if near else "",
            "distance": near[1] if near else 0,
            "photo": self._photo(found.points, stamp, rotation, position),
        }
        self.get_logger().info(json.dumps({k: v for k, v in entry.items() if k != "photo"}))
        self._things.append(entry)
        self._say.publish(String(data=f"Something new is lying on the floor{where}."))
        report = {"things": self._things[-self.KEEP :]}
        self._publisher.publish(String(data=json.dumps(report)))

    def _photo(self, points, stamp: float, rotation, position) -> str:
        """The camera image of that moment with the thing boxed, as a base64 JPEG."""
        raw = nearest(self._images, stamp)
        if raw is None or self._intrinsics is None:
            return ""
        data = deserialize_message(raw, CompressedImage).data
        image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        fx, fy, cx, cy = self._intrinsics
        x, y, z = ((points - position) @ rotation).T
        ahead = z > 0.05
        if image is None or not ahead.any():
            return ""
        u = fx * x[ahead] / z[ahead] + cx
        v = fy * y[ahead] / z[ahead] + cy
        cv2.rectangle(
            image,
            (int(u.min()) - 4, int(v.min()) - 4),
            (int(u.max()) + 4, int(v.max()) + 4),
            (40, 40, 230),
            3,
        )
        jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])[1]
        return base64.b64encode(jpeg.tobytes()).decode()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Lookout()
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
