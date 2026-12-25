"""Finds people with the camera, places them on the map and follows them over time.

/camera/image_raw  -> detector -> /people/detections (boxes in the image)
/camera/points, /scan -> position on the map -> tracker -> /people/tracks
"""

from __future__ import annotations

import math
import struct
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from rover_interfaces.msg import Person, PersonArray
from rover_people import locate
from rover_people.detector import Box, Detector, model_path
from rover_people.tracker import Detection, Settings, Track, Tracker

# Only the latest message counts, and a lost image is no loss: the next one comes in 0.1 s.
SENSOR = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
KEEP = 5  # recent clouds and scans, to find the one nearest to an image
MAX_OFFSET = 0.12  # s between an image and the cloud or scan used with it
MAX_WAIT = 1.0  # s an image waits for the transform of its time


def seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def raw_stamp(raw: bytes) -> float:
    """The header's time in a serialised message: it comes right after the 4 bytes that CDR adds."""
    sec, nanosec = struct.unpack_from("<iI" if raw[1] & 1 else ">iI", raw, 4)
    return sec + nanosec * 1e-9


def rotation(q) -> np.ndarray:
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def move(points: np.ndarray, transform: TransformStamped) -> np.ndarray:
    t = transform.transform.translation
    return points @ rotation(transform.transform.rotation).T + (t.x, t.y, t.z)


def image_array(msg: Image) -> np.ndarray:
    """The image as BGR, which the network was trained on."""
    if msg.encoding not in ("rgb8", "bgr8"):
        raise ValueError(f"unsupported image encoding {msg.encoding}")
    pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width * 3]
    pixels = pixels.reshape(msg.height, msg.width, 3)
    return pixels[:, :, ::-1] if msg.encoding == "rgb8" else pixels


def cloud_points(msg: PointCloud2) -> np.ndarray:
    offsets = {f.name: f.offset for f in msg.fields}
    layout = np.dtype(
        {
            "names": ["x", "y", "z"],
            "formats": ["<f4"] * 3,
            "offsets": [offsets[name] for name in "xyz"],
            "itemsize": msg.point_step,
        }
    )
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.row_step)
    cloud = np.frombuffer(rows[:, : msg.width * msg.point_step].tobytes(), layout)
    points = np.column_stack([cloud["x"], cloud["y"], cloud["z"]]).astype(float)
    return points[np.isfinite(points).all(axis=1)]


def scan_points(msg: LaserScan) -> np.ndarray:
    ranges = np.asarray(msg.ranges, dtype=float)
    angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment
    hit = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
    x, y = ranges[hit] * np.cos(angles[hit]), ranges[hit] * np.sin(angles[hit])
    return np.column_stack([x, y, np.zeros_like(x)])


def nearest(messages, stamp: float) -> bytes | None:
    """The serialised message closest in time to `stamp`, None if there is none close enough."""
    best = min(messages, key=lambda raw: abs(raw_stamp(raw) - stamp), default=None)
    return best if best and abs(raw_stamp(best) - stamp) <= MAX_OFFSET else None


class PeopleNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("people", **kwargs)
        self._map_frame = self.declare_parameter("map_frame", "map").value
        self._base_frame = self.declare_parameter("base_frame", "base_footprint").value
        self._period = 1.0 / self.declare_parameter("rate", 5.0).value
        self._sigma = self.declare_parameter("position_sigma", 0.08).value
        self._sigma_per_metre = self.declare_parameter("position_sigma_per_metre", 0.02).value
        self._max_range = self.declare_parameter("max_range", 8.0).value
        model = self.declare_parameter("model", "yolox_nano").value
        self._detector = self._load(
            model,
            self.declare_parameter("min_score", 0.3).value,
            self.declare_parameter("threads", 1).value,
        )
        self._tracker = Tracker(
            Settings(
                confirm_hits=self.declare_parameter("confirm_hits", 3).value,
                max_unseen=self.declare_parameter("max_unseen", 2.5).value,
            )
        )
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._info: CameraInfo | None = None
        # Serialised: unpacking every image and cloud costs as much as a small network.
        self._clouds: deque[bytes] = deque(maxlen=KEEP)
        self._scans: deque[bytes] = deque(maxlen=KEEP)
        self._pending: deque[tuple[Header, list[Box]]] = deque()  # detected, not yet on the map
        self._due = 0.0
        self._last_image = 0.0

        self._detections = self.create_publisher(Detection2DArray, "people/detections", 10)
        self._tracks = self.create_publisher(PersonArray, "people/tracks", 10)
        self.create_subscription(
            CameraInfo, "camera/camera_info", lambda m: setattr(self, "_info", m), SENSOR
        )
        for kind, topic, callback in (
            (PointCloud2, "camera/points", self._on_cloud),
            (LaserScan, "scan", self._on_scan),
            (Image, "camera/image_raw", self._on_image),
        ):
            self.create_subscription(kind, topic, callback, SENSOR, raw=True)
        self.create_timer(0.05, self._place)
        self.get_logger().info(f"ready, looking for people with {model}")

    def _load(self, model: str, min_score: float, threads: int):
        path = Path(model)
        return Detector(path if path.is_file() else model_path(model), min_score, threads=threads)

    def _on_cloud(self, raw: bytes) -> None:
        self._clouds.append(raw)

    def _on_scan(self, raw: bytes) -> None:
        self._scans.append(raw)

    def _on_image(self, raw: bytes) -> None:
        stamp = raw_stamp(raw)
        if stamp < self._last_image:
            self._due = 0.0  # the clock was set back: a new simulation
        self._last_image = stamp
        if stamp < self._due - 0.01:
            return
        # Keep the pace, but do not catch up after a break.
        self._due = max(self._due + self._period, stamp + self._period / 2)
        msg = deserialize_message(raw, Image)
        boxes = self._detector.detect(image_array(msg))
        self._publish_boxes(msg, boxes)
        # The pixels are not needed any more, only the header.
        self._pending.append((msg.header, boxes))

    def _publish_boxes(self, image: Image, boxes: list[Box]) -> None:
        msg = Detection2DArray(header=image.header)
        for box in boxes:
            detection = Detection2D(header=image.header)
            detection.bbox.center.position.x = (box.left + box.right) / 2
            detection.bbox.center.position.y = (box.top + box.bottom) / 2
            detection.bbox.size_x = box.right - box.left
            detection.bbox.size_y = box.bottom - box.top
            result = ObjectHypothesisWithPose()
            result.hypothesis.class_id = "person"
            result.hypothesis.score = box.score
            detection.results.append(result)
            msg.detections.append(detection)
        self._detections.publish(msg)

    def _place(self) -> None:
        """Puts the detections of every image whose transform has arrived on the map."""
        while self._pending and self._info:
            header, boxes = self._pending[0]
            age = self.get_clock().now().nanoseconds * 1e-9 - seconds(header.stamp)
            points = None
            if self._newest() >= seconds(header.stamp) or age > MAX_WAIT / 2:
                points = self._measure(header)
            if points is None:
                if age <= MAX_WAIT:
                    return
                self._pending.popleft()  # no transform: SLAM has not started or stands still
                continue
            self._pending.popleft()
            robot, camera, depth, legs = points
            found = [d for d in (self._locate(b, camera, depth, legs) for b in boxes) if d]
            tracks = self._tracker.update(seconds(header.stamp), found)
            self._publish_tracks(header, robot, tracks)

    def _newest(self) -> float:
        """Until when both range sensors have reported."""
        return min(
            (raw_stamp(m[-1]) if m else 0.0 for m in (self._clouds, self._scans)),
        )

    def _measure(self, header) -> tuple | None:
        """Robot, camera and the points of both range sensors at the image's time, on the map."""
        nothing = np.empty((0, 3))
        try:
            view = self._tf.lookup_transform(
                self._map_frame, header.frame_id, Time.from_msg(header.stamp)
            )
            robot = self._tf.lookup_transform(
                self._map_frame, self._base_frame, Time.from_msg(header.stamp)
            )
            measured = []
            for messages, kind, convert in (
                (self._clouds, PointCloud2, cloud_points),
                (self._scans, LaserScan, scan_points),
            ):
                raw = nearest(messages, seconds(header.stamp))
                if raw is None:
                    measured.append(nothing)
                    continue
                msg = deserialize_message(raw, kind)
                pose = self._tf.lookup_transform(
                    self._map_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp)
                )
                measured.append(move(convert(msg), pose))
        except TransformException:
            return None
        t, k = view.transform.translation, self._info.k
        camera = locate.Camera(
            k[0], k[4], k[2], k[5], rotation(view.transform.rotation), np.array([t.x, t.y, t.z])
        )
        return robot, camera, *measured

    def _locate(self, box: Box, camera, depth: np.ndarray, legs: np.ndarray) -> Detection | None:
        # The lidar steps in where the depth camera does not reach: beyond 5 m, and at the sides,
        # where the colour camera sees 15 degrees more.
        spot = locate.locate(box, depth, camera, locate.DEPTH) or locate.locate(
            box, legs, camera, locate.LIDAR
        )
        if spot is None:
            return None
        distance = math.hypot(spot[0] - camera.position[0], spot[1] - camera.position[1])
        if distance > self._max_range:
            return None
        sigma = self._sigma + self._sigma_per_metre * distance
        return Detection(*spot, sigma=sigma, confidence=box.score)

    def _publish_tracks(self, header, robot: TransformStamped, tracks: list[Track]) -> None:
        msg = PersonArray()
        at, msg.robot.orientation = robot.transform.translation, robot.transform.rotation
        msg.robot.position.x, msg.robot.position.y, msg.robot.position.z = at.x, at.y, at.z
        msg.header.stamp, msg.header.frame_id = header.stamp, self._map_frame
        for track in tracks:
            x, y, vx, vy = track.state.tolist()
            person = Person(id=track.id, confidence=track.confidence, unseen=track.unseen)
            person.pose.pose.position.x, person.pose.pose.position.y = x, y
            yaw = math.atan2(vy, vx)
            person.pose.pose.orientation.z = math.sin(yaw / 2)
            person.pose.pose.orientation.w = math.cos(yaw / 2)
            person.twist.twist.linear.x, person.twist.twist.linear.y = vx, vy
            for covariance, first in ((person.pose.covariance, 0), (person.twist.covariance, 2)):
                block = track.covariance[first : first + 2, first : first + 2]
                covariance[0], covariance[1], covariance[6], covariance[7] = block.ravel().tolist()
            msg.people.append(person)
        self._tracks.publish(msg)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PeopleNode()
    # The default executor spends more on /clock and /tf, 450 messages a second, than the network
    # takes to look for people.
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
