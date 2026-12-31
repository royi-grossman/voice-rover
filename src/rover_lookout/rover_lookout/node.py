"""Watches the floor while the robot drives and reports things that were not there before.

Five times a second /people/tracks carries the time of a camera image and the robot's pose then.
Every second message the depth cloud of that moment is looked at; see core.py for the rule.
"""

from __future__ import annotations

import array
import math
from collections import deque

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
from std_msgs.msg import Bool, String

from rover_geometry import Mounts, cloud_xyz, quaternion_matrix, seconds
from rover_interfaces.msg import ArmState, FallenThing, FallenThingArray, PersonArray, PlaceArray
from rover_lookout import core

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def stamp_of(raw: bytes) -> float:
    """The stamp of a serialized message that begins with a header."""
    order = "little" if raw[1] == 1 else "big"
    return int.from_bytes(raw[4:8], order, signed=True) + int.from_bytes(raw[8:12], order) * 1e-9


def nearest(messages, stamp: float, within: float = 0.15) -> bytes | None:
    best = min(messages, key=lambda raw: abs(stamp_of(raw) - stamp), default=None)
    return best if best is not None and abs(stamp_of(best) - stamp) <= within else None


class Lookout(Node):
    KEEP = 10  # reports on the console
    # With a localisation watch running, a report waits this long (s): a robot that has just been
    # moved sees "new things" for a moment before it notices.
    HOLD = 3.0
    # A box the robot has put down is new on the floor too, but no news. It lies this near (m) to
    # where the robot stood then.
    REACH = 1.2
    # And it is found soon (s). In the logs of earlier runs such reports came 0.8 to 3.3 s after the
    # robot let go, 21 of 21. What turns up there later is news again.
    EXCUSED = 10.0

    def __init__(self, **kwargs) -> None:
        super().__init__("lookout", **kwargs)
        self._floor = core.Floor()
        self._mounts = Mounts(self)
        self._places: dict[str, tuple[float, float]] = {}
        self._intrinsics: tuple | None = None
        self._images: deque[bytes] = deque(maxlen=12)
        self._clouds: deque[bytes] = deque(maxlen=12)
        self._things: list[FallenThing] = []
        self._count = 0
        self._turn = 0
        self._lost = False
        self._at: tuple[float, float] | None = None  # the robot
        self._now = 0.0  # s, by the stamps of what it is told
        self._holding = ""  # the box in its arm
        self._put: deque = deque(maxlen=4)  # when, and where it stood, as it let go
        self._held: list = []  # (when to say it, the arguments of _report)
        self._publisher = self.create_publisher(FallenThingArray, "lookout/report", LATCHED)
        self._say = self.create_publisher(String, "voice/say", 10)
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
        self.create_subscription(Bool, "localisation/lost", self._on_lost, LATCHED)
        self.create_subscription(ArmState, "arm/state", self._on_arm, LATCHED)

    def _on_places(self, msg: PlaceArray) -> None:
        self._places = {p.name: (p.pose.position.x, p.pose.position.y) for p in msg.places}

    def _on_arm(self, msg: ArmState) -> None:
        if self._holding and not msg.holding and self._at:
            self._put.append((self._now, self._at))
        self._holding = msg.holding

    def _mine(self, position) -> bool:
        """Whether that is a box the robot has just put there. Each one explains one thing."""
        for put in self._put:
            since, at = put
            if self._now - since <= self.EXCUSED and math.dist(at, position) < self.REACH:
                self._put.remove(put)
                return True
        return False

    def _on_info(self, msg: CameraInfo) -> None:
        self._intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def _on_lost(self, msg: Bool) -> None:
        if msg.data:
            # What was just seen was put at the wrong place: forget it, reports and floor alike.
            self._floor, self._held = core.Floor(), []
            self._put.clear()
        self._lost = msg.data

    def _on_people(self, msg: PersonArray) -> None:
        if self._lost:
            return
        self._at = msg.robot.position.x, msg.robot.position.y
        self._now = now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        while self._held and now >= self._held[0][0]:
            self._report(*self._held.pop(0)[1])
        self._turn += 1
        if self._turn % 2:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        raw = nearest(self._clouds, stamp)
        if raw is None:
            return
        cloud = deserialize_message(raw, PointCloud2)
        depth = self._mounts.at(cloud.header.frame_id, seconds(cloud.header.stamp))
        camera = self._mounts.at("camera_optical_frame", stamp)
        if depth is None or camera is None:
            return
        at, q = msg.robot.position, msg.robot.orientation
        turn = quaternion_matrix(q.x, q.y, q.z, q.w)
        shift = np.array([at.x, at.y, 0.0])
        points = (cloud_xyz(cloud) @ depth[0].T + depth[1]) @ turn.T + shift
        people = [(p.pose.pose.position.x, p.pose.pose.position.y) for p in msg.people]
        eye = turn @ camera[1] + shift
        for found in self._floor.look(points, eye, np.array(people) if people else None):
            if self._mine(found.position):
                self.get_logger().info(f"my own box at {found.position}")
                continue
            report = (found, stamp, turn @ camera[0], eye)
            if self.count_publishers("localisation/lost"):
                self._held.append((stamp + self.HOLD, report))
            else:
                self._report(*report)

    def _report(self, found: core.Found, stamp: float, rotation, position) -> None:
        near = core.nearest_place(found.position, self._places)
        where = f" near {near[0]}" if near else ""
        self._count += 1
        thing = FallenThing(id=self._count, place=near[0] if near else "")
        thing.header.frame_id = "map"
        thing.header.stamp.sec = int(stamp)
        thing.header.stamp.nanosec = int((stamp % 1.0) * 1e9)
        thing.pose.position.x, thing.pose.position.y = found.position
        thing.pose.orientation.w = 1.0
        thing.distance = float(near[1]) if near else 0.0
        jpeg = self._photo(found.points, stamp, rotation, position)
        if jpeg:
            thing.photo.header = thing.header
            thing.photo.format = "jpeg"
            thing.photo.data = array.array("B", jpeg)
        self.get_logger().info(f"new on the floor at {found.position}{where}")
        self._things = [*self._things, thing][-self.KEEP :]
        self._say.publish(String(data=f"Something new is lying on the floor{where}."))
        report = FallenThingArray(things=self._things)
        report.header.frame_id = "map"
        report.header.stamp = thing.header.stamp
        self._publisher.publish(report)

    def _photo(self, points, stamp: float, rotation, position) -> bytes:
        """The camera image of that moment with the thing boxed, as a JPEG."""
        raw = nearest(self._images, stamp)
        if raw is None or self._intrinsics is None:
            return b""
        data = deserialize_message(raw, CompressedImage).data
        image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        fx, fy, cx, cy = self._intrinsics
        x, y, z = ((points - position) @ rotation).T
        ahead = z > 0.05
        if image is None or not ahead.any():
            return b""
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
        return jpeg.tobytes()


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
