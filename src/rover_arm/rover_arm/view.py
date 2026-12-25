"""Lets people watch what the arm is doing and why. Nothing here moves anything."""

from __future__ import annotations

from collections.abc import Mapping, Sequence

import numpy as np
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, JointState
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
        tags: Mapping[int, str],
        box_width: float,
        fingers: Sequence[str],
        pad_gap: float,
        **options,
    ) -> None:
        self.stage = self.item = ""
        self.target: tuple[float, float, float] | None = None  # in odom: the robot moves
        self._path: list[Point] = []
        self._joints: dict[str, float] = {}
        self._camera: CameraInfo | None = None
        self._node, self._tf, self._tags = node, tf, tags
        self._box_width, self._fingers, self._pad_gap = box_width, fingers, pad_gap
        self._publisher = node.create_publisher(ArmView, "arm/view", 1)
        node.create_subscription(JointState, "joint_states", self._on_joints, 1, **options)
        node.create_subscription(CameraInfo, "camera/camera_info", self._on_camera, 1, **options)
        node.create_timer(PERIOD, self._publish, **options)

    def begin(self, item: str) -> None:
        self.stage, self.item, self.target, self._path = "", item, None, []

    def end(self) -> None:
        self.begin("")

    def plan(self, trajectory: JointTrajectory) -> None:
        order = [trajectory.joint_names.index(name) for name in kinematics.JOINTS]
        way = [kinematics.position([p.positions[i] for i in order]) for p in trajectory.points]
        self._path = [point(xyz) for xyz in thin(way)]

    def _on_joints(self, msg: JointState) -> None:
        self._joints.update(zip(msg.name, msg.position, strict=True))

    def _on_camera(self, msg: CameraInfo) -> None:
        self._camera = msg

    def _pose(self, parent: str, child: str) -> tuple[np.ndarray, np.ndarray]:
        pose = self._tf.lookup_transform(parent, child, Time()).transform
        t = pose.translation
        return vision.matrix(pose.rotation), np.array([t.x, t.y, t.z])

    def _publish(self) -> None:
        if not self._publisher.get_subscription_count() or self._camera is None:
            return
        if any(name not in self._joints for name in (*kinematics.JOINTS, *self._fingers)):
            return
        msg = ArmView(stage=self.stage, item=self.item, path=self._path)
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = BASE
        target = self.target
        try:
            camera = self._pose(BASE, self._camera.header.frame_id)
            if target is not None:
                rotation, translation = self._pose(BASE, ODOM)
                msg.target = [point(rotation @ np.array(target) + translation)]
        except TransformException:
            return
        matrix = projection(np.array(self._camera.k).reshape(3, 3), *camera)
        msg.projection = matrix.ravel().tolist()
        links = kinematics.links([self._joints[name] for name in kinematics.JOINTS])
        msg.joints = [point(xyz) for xyz in links]
        msg.gap = self._pad_gap + sum(self._joints[name] for name in self._fingers)
        msg.box_width = float(self._box_width)
        msg.tag_ids, msg.tag_names = list(self._tags), list(self._tags.values())
        self._publisher.publish(msg)
