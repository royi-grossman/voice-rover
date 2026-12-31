"""The places executable fed with what apriltag_ros would publish."""

import math
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from apriltag_msgs.msg import AprilTagDetection, AprilTagDetectionArray
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from rover_interfaces.msg import Place, PlaceArray
from rover_interfaces.srv import SavePlace


def executable(package, name):
    """The binary itself: killing `ros2 run` would leave it running."""
    return str(Path(get_package_prefix(package)) / "lib" / package / name)


LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
CONFIG = Path(__file__).parents[1] / "config" / "places.yaml"


def transform(stamp, parent, child, xyz, quaternion=(0.0, 0.0, 0.0, 1.0)):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
    v, q = t.transform.translation, t.transform.rotation
    v.x, v.y, v.z = xyz
    q.x, q.y, q.z, q.w = quaternion
    return t


class World(Node):
    def __init__(self):
        super().__init__("world")
        self.latest = {}
        self.tf = TransformBroadcaster(self)
        self.detections = self.create_publisher(AprilTagDetectionArray, "detections", 10)
        self.map = self.create_publisher(OccupancyGrid, "map", LATCHED)
        self.graph = self.create_publisher(MarkerArray, "slam_toolbox/graph_visualization", 1)
        self.create_subscription(PlaceArray, "places", self._on_places, LATCHED)
        self.dock, self.detected = None, []
        self.create_subscription(PoseStamped, "charging_dock", self._on_dock, LATCHED)
        self.create_subscription(PoseStamped, "detected_dock_pose", self.detected.append, 10)
        self.save = self.create_client(SavePlace, "places/save")
        self.robot_x = 0.0
        self.create_timer(0.05, self._publish_robot)
        grid = OccupancyGrid()
        grid.info.resolution, grid.info.width, grid.info.height = 0.1, 100, 100
        grid.info.origin.position.x = grid.info.origin.position.y = -5.0
        grid.data = [0] * 10000
        self.map.publish(grid)

    def _on_places(self, message):
        self.latest = {place.name: place for place in message.places}

    def _on_dock(self, message):
        self.dock = message

    def _publish_robot(self):
        stamp = self.get_clock().now().to_msg()
        self.tf.sendTransform(transform(stamp, "map", "base_footprint", (self.robot_x, 0.0, 0.0)))

    def see_tag(self, margin=80.0):
        """A sign at (3, 0) facing back towards the camera, which is 1.5 m from it."""
        stamp = self.get_clock().now().to_msg()
        message = AprilTagDetectionArray()
        message.header.stamp, message.header.frame_id = stamp, "camera_optical_frame"
        message.detections = [AprilTagDetection(family="tag36h11", id=1, decision_margin=margin)]
        self.detections.publish(message)
        # As apriltag_ros does it: the transforms follow the detections.
        self.tf.sendTransform(
            [
                # Optical frame (z forward) looking along +x of the map.
                transform(
                    stamp, "map", "camera_optical_frame", (1.5, 0.0, 0.4), (-0.5, 0.5, -0.5, 0.5)
                ),
                # Tag z axis pointing back at the camera: half a turn about the optical x axis.
                transform(
                    stamp,
                    "camera_optical_frame",
                    "tag36h11:1",
                    (0.0, 0.0, 1.5),
                    (1.0, 0.0, 0.0, 0.0),
                ),
            ]
        )  # fmt: skip


@pytest.fixture
def world():
    process = subprocess.Popen(
        [executable("rover_places", "places"), "--ros-args", "--params-file", str(CONFIG)]
        + ["-p", "dock_tag:=1"]
    )
    rclpy.init()
    node = World()

    def until(condition, timeout=20.0, act=None):
        deadline = time.monotonic() + timeout
        next_act = 0.0
        while not condition():
            assert time.monotonic() < deadline, f"places={list(node.latest)}"
            if act and time.monotonic() >= next_act:
                act()
                next_act = time.monotonic() + 0.3
            rclpy.spin_once(node, timeout_sec=0.05)

    node.until = until
    until(node.save.service_is_ready)
    yield node
    node.destroy_node()
    rclpy.shutdown()
    process.terminate()
    process.wait(timeout=10)


def graph_message(dy):
    message = MarkerArray()
    for i, (x, y) in enumerate([(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (1.5, 1.0)]):
        marker = Marker(ns="slam_toolbox", id=i, action=Marker.ADD)
        marker.pose.position.x, marker.pose.position.y = x, y + dy
        message.markers.append(marker)
    return message


def test_learns_a_sign_keeps_home_and_follows_slam(world):
    world.until(lambda: "home" in world.latest)
    assert world.latest["home"].source == Place.START
    world.graph.publish(graph_message(0.0))

    world.until(lambda: "area A" in world.latest, act=world.see_tag)
    pose = world.latest["area A"].pose
    assert (pose.position.x, pose.position.y) == pytest.approx(
        (1.5, 0.0), abs=0.05
    )  # before the square
    assert abs(2 * math.atan2(pose.orientation.z, pose.orientation.w)) < 0.05, "faces the sign"
    assert world.latest["area A"].observations >= 5

    world.until(
        lambda: world.latest["area A"].pose.position.y == pytest.approx(0.5, abs=0.05),
        act=lambda: world.graph.publish(graph_message(0.5)),
    )


def test_weak_detections_are_ignored_and_a_place_can_be_saved(world):
    for _ in range(8):
        world.see_tag(margin=5.0)
        rclpy.spin_once(world, timeout_sec=0.3)
    world.robot_x = 1.0
    world.until(lambda: "home" in world.latest)
    future = world.save.call_async(SavePlace.Request(name="kitchen", use_current_pose=True))
    world.until(future.done)
    assert future.result().success
    world.until(lambda: "kitchen" in world.latest)
    assert world.latest["kitchen"].source == Place.VOICE
    assert "area A" not in world.latest


def test_home_cannot_be_saved_over(world):
    world.until(lambda: "home" in world.latest)
    world.until(world.save.service_is_ready)
    future = world.save.call_async(SavePlace.Request(name="home", use_current_pose=True))
    world.until(future.done)
    assert not future.result().success
    assert world.latest["home"].source == Place.START


def test_a_charging_sign_gives_a_dock_and_follows_what_the_camera_sees(world):
    world.until(lambda: world.dock and world.detected, act=world.see_tag)
    for pose in (world.dock, world.detected[-1]):
        assert pose.header.frame_id == "map"
        # 0.9 m in front of the sign at (3, 0) and 0.35 m to the side that is free.
        assert pose.pose.position.x == pytest.approx(2.1, abs=0.02)
        assert abs(pose.pose.position.y) == pytest.approx(0.35, abs=0.02)
        assert abs(pose.pose.orientation.z) < 0.02, "faces the sign"
    # The docking server drops views that are too old, so they carry the time of the image.
    age = world.get_clock().now().nanoseconds * 1e-9 - world.detected[-1].header.stamp.sec
    assert age < 3.0
