"""Photographs every stop of a patrol or tour and says what changed since the last visit.

It only keeps the newest messages and looks at them when the robot arrives, so it costs little
while driving. The robot's pose comes from /people/tracks, which carries it five times a second.
"""

from __future__ import annotations

import array
import math
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point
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
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from rover_geometry import cloud_xyz, mount, quaternion_matrix
from rover_interfaces.msg import (
    MissionStatus,
    PersonArray,
    PlaceArray,
    PlaceVisit,
    PlaceVisitArray,
)
from rover_nightwatch import core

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


class Nightwatch(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("nightwatch", **kwargs)
        self._folder = Path(self.declare_parameter("folder", "out/night_patrol").value)
        self._arrivals = core.Arrivals(MissionStatus.NAVIGATING, MissionStatus.SUCCEEDED)
        self._static: dict = {}
        self._places: dict[str, tuple[float, float]] = {}
        self._robot: tuple[float, float, float] | None = None
        self._people: list[tuple[float, float]] = []
        self._image: bytes | None = None
        self._cloud: bytes | None = None
        self._intrinsics: tuple | None = None
        self._last: dict[str, core.View] = {}
        self._visits: dict[str, PlaceVisit] = {}
        self._publisher = self.create_publisher(PlaceVisitArray, "night_patrol/report", LATCHED)
        self._say = self.create_publisher(String, "voice/say", 10)
        self.create_subscription(TFMessage, "/tf_static", self._on_static, STATIC)
        self.create_subscription(PlaceArray, "places", self._on_places, LATCHED)
        self.create_subscription(PersonArray, "people/tracks", self._on_people, 10)
        self.create_subscription(CameraInfo, "camera/camera_info", self._on_info, 1)
        # Kept as bytes: decoding every message would cost far more than this whole node.
        for kind, topic, keep in (
            (CompressedImage, "camera/image_raw/compressed", "_image"),
            (PointCloud2, "camera/points", "_cloud"),
        ):
            self.create_subscription(
                kind,
                topic,
                lambda raw, keep=keep: setattr(self, keep, raw),
                qos_profile_sensor_data,
                raw=True,
            )
        self.create_subscription(MissionStatus, "mission/status", self._on_status, LATCHED)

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

    def _on_people(self, msg: PersonArray) -> None:
        at, q = msg.robot.position, msg.robot.orientation
        self._robot = (at.x, at.y, 2.0 * math.atan2(q.z, q.w))
        self._people = [(p.pose.pose.position.x, p.pose.pose.position.y) for p in msg.people]

    def _on_info(self, msg: CameraInfo) -> None:
        self._intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def _on_status(self, msg: MissionStatus) -> None:
        robot = None if self._robot is None else self._robot[:2]
        place = self._arrivals.on_status(msg.state, msg.place, robot, self._places)
        if place is None:
            return
        view = self._view()
        if view is None:
            self.get_logger().warning(f"no photo at {place}: camera data is missing")
            return
        self._visit(place, view)

    def _view(self) -> core.View | None:
        if None in (self._image, self._cloud, self._intrinsics, self._robot):
            return None
        image = cv2.imdecode(
            np.frombuffer(deserialize_message(self._image, CompressedImage).data, np.uint8),
            cv2.IMREAD_COLOR,
        )
        cloud = deserialize_message(self._cloud, PointCloud2)
        camera = mount(self._static, "camera_optical_frame")
        depth = mount(self._static, cloud.header.frame_id)
        if image is None or camera is None or depth is None:
            return None
        x, y, yaw = self._robot
        turn = quaternion_matrix(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
        shift = np.array([x, y, 0.0])
        points = (cloud_xyz(cloud) @ depth[0].T + depth[1]) @ turn.T + shift
        return core.View(
            image, points, turn @ camera[0], turn @ camera[1] + shift, self._intrinsics, yaw
        )

    def _visit(self, place: str, view: core.View) -> None:
        old = self._last.get(place)
        self._last[place] = view
        visit = PlaceVisit(place=place, visit=1, taken=Time(nanoseconds=time.time_ns()).to_msg())
        if place in self._visits:
            visit.visit = self._visits[place].visit + 1
        if old is None or not core.comparable(old, view):
            picture = view.image
        else:
            people = np.array(self._people) if self._people else None
            new_things = core.appeared(old, view, people)
            gone = core.appeared(view, old, people)
            picture = core.comparison(old, view, new_things, gone)
            visit.compared = True
            visit.appeared = [Point(x=x, y=y) for x, y in (c.position for c in new_things)]
            visit.gone = [Point(x=x, y=y) for x, y in (c.position for c in gone)]
            if new_things or gone:
                self._say.publish(String(data=f"Something has changed at {place}."))
        self.get_logger().info(
            f"{place}, visit {visit.visit}: {len(visit.appeared)} new, {len(visit.gone)} gone"
            if visit.compared
            else f"{place}, visit {visit.visit}: not compared"
        )
        self._save(place, visit.visit, picture)
        scale = min(1.0, 1000 / picture.shape[1])
        small = cv2.resize(picture, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        jpeg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 80])[1]
        visit.photo.format = "jpeg"
        visit.photo.data = array.array("B", jpeg.tobytes())
        self._visits[place] = visit
        report = PlaceVisitArray(visits=list(self._visits.values()))
        report.header.frame_id = "map"
        report.header.stamp = self.get_clock().now().to_msg()
        self._publisher.publish(report)

    def _save(self, place: str, visit: int, picture: np.ndarray) -> None:
        try:
            self._folder.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
            name = f"{stamp}_{place.replace(' ', '-')}_{visit}.jpg"
            cv2.imwrite(str(self._folder / name), picture)
        except (OSError, cv2.error) as error:
            self.get_logger().warning(f"photo not saved: {error}")


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Nightwatch()
    # As in rover_people: the default executor spends far more on /clock than this node does.
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
