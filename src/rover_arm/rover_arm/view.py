"""Lets people watch what the arm is doing and why. Nothing here moves anything."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence

import numpy as np
from geometry_msgs.msg import Point, Pose
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from tf2_ros import Buffer, TransformException
from trajectory_msgs.msg import JointTrajectory

from rover_arm import kinematics, vision
from rover_interfaces.msg import ArmView

BASE, ODOM = "base_footprint", "odom"
PERIOD = 0.1  # s
MAX_POINTS = 60


def projection(camera: np.ndarray, rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    """3x4, takes a point (x, y, z, 1) of the robot's frame to (u w, v w, w) in the image.

    `rotation` and `translation` are the camera's pose in the robot's frame.
    """
    return camera @ np.column_stack((rotation.T, -rotation.T @ translation))


def thin(points: list, limit: int = MAX_POINTS) -> list:
    """At most `limit` of the points, evenly spread, with the first and the last."""
    if len(points) <= limit:
        return points
    return [points[round(i * (len(points) - 1) / (limit - 1))] for i in range(limit)]


def point(xyz) -> Point:
    return Point(**dict(zip("xyz", map(float, xyz), strict=True)))


class View:
    """Publishes `arm/view`. The arm's node tells it the stage, the target and each new plan."""

    def __init__(
        self,
        node: Node,
        tf: Buffer,
        joints: Mapping[str, float],
        tags: Mapping[int, str],
        held: float,
        **options,
    ) -> None:
        """`joints`: the latest positions by name, kept up to date by the node.
        `held`: kPa of vacuum above which a box is on the cups."""
        self.stage = self.item = ""
        self.target: tuple[float, float, float] | None = None  # in odom: the robot moves
        self.boxes: dict[str, vision.Upright] = {}  # as last seen, in odom
        self._path: list[Point] = []
        self._camera: CameraInfo | None = None
        self._node, self._tf, self._joints, self._tags = node, tf, joints, tags
        self.box_size: Sequence[float] = (0.0, 0.0, 0.0)  # of the one it is about
        self._held = held
        self.vacuum = 0.0  # kPa
        self._publisher = node.create_publisher(ArmView, "arm/view", 1)
        node.create_subscription(CameraInfo, "camera/camera_info", self._on_camera, 1, **options)
        node.create_timer(PERIOD, self._publish, **options)

    def begin(self, item: str, size: Sequence[float] = (0.0, 0.0, 0.0)) -> None:
        self.box_size = size
        self.stage, self.item, self.target, self._path = "", item, None, []
        self.boxes.clear()

    def end(self) -> None:
        self.begin("")

    def plan(self, trajectory: JointTrajectory) -> None:
        order = [trajectory.joint_names.index(name) for name in kinematics.JOINTS]
        way = [kinematics.position([p.positions[i] for i in order]) for p in trajectory.points]
        self._path = [point(xyz) for xyz in thin(way)]

    def _on_camera(self, msg: CameraInfo) -> None:
        self._camera = msg

    def _pose(self, parent: str, child: str) -> tuple[np.ndarray, np.ndarray]:
        pose = self._tf.lookup_transform(parent, child, Time()).transform
        t = pose.translation
        return vision.matrix(pose.rotation), np.array([t.x, t.y, t.z])

    def _publish(self) -> None:
        if not self._publisher.get_subscription_count() or self._camera is None:
            return
        if any(name not in self._joints for name in kinematics.JOINTS):
            return
        msg = ArmView(stage=self.stage, item=self.item, path=self._path)
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = BASE
        target = self.target
        try:
            camera = self._pose(BASE, self._camera.header.frame_id)
            boxes = dict(self.boxes)
            if target is not None or boxes:
                rotation, translation = self._pose(BASE, ODOM)
            if target is not None:
                msg.target = [point(rotation @ np.array(target) + translation)]
            for name, box in boxes.items():
                middle = np.array([box.x, box.y, box.z + self.box_size[2] / 2])
                yaw = box.yaw + math.atan2(rotation[1, 0], rotation[0, 0])
                pose = Pose(position=point(rotation @ middle + translation))
                pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                msg.box_names.append(name)
                msg.boxes.append(pose)
        except TransformException:
            return
        matrix = projection(np.array(self._camera.k).reshape(3, 3), *camera)
        msg.projection = matrix.ravel().tolist()
        links = kinematics.links([self._joints[name] for name in kinematics.JOINTS])
        msg.joints = [point(xyz) for xyz in links]
        msg.vacuum, msg.vacuum_held = float(self.vacuum), self._held
        msg.box_width, msg.box_height = float(self.box_size[0]), float(self.box_size[2])
        msg.tag_ids, msg.tag_names = list(self._tags), list(self._tags.values())
        self._publisher.publish(msg)
