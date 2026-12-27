"""The node with made-up sensors and a detector that is told where to look."""

import math
import time

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2, PointField
from tf2_ros import TransformBroadcaster
from vision_msgs.msg import Detection2DArray

from rover_interfaces.msg import PersonArray
from rover_people import node as people
from rover_people.detector import Box

HEIGHT = 0.25
FOCAL = 280.0
OPTICAL = (-0.5, 0.5, -0.5, 0.5)  # x right, y down, z forward


class FakeDetector:
    boxes = []

    def detect(self, image):
        assert image.shape == (500, 800, 3)
        return list(self.boxes)


def cloud(stamp, points):
    fields = [
        PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, n in enumerate("xyz")
    ]
    data = np.asarray(points, dtype="<f4")
    msg = PointCloud2(fields=fields, point_step=12, row_step=12 * len(data))
    msg.height, msg.width, msg.data = 1, len(data), data.tobytes()
    msg.header.stamp, msg.header.frame_id = stamp, "camera_link"
    return msg


def person_at(x, y, sensor_height):
    """Points on the front of a person, in the camera's body axes, and the box around them."""
    rng = np.random.default_rng(0)
    side, up = rng.uniform(-0.2, 0.2, 400), rng.uniform(0.05, 1.7, 400) - sensor_height
    points = np.column_stack([np.full(400, x), y + side, up])
    u, v = 400 - FOCAL * points[:, 1] / x, 250 - FOCAL * points[:, 2] / x
    return points, Box(u.min(), v.min(), u.max(), v.max(), 0.9)


class World:
    """A robot standing at (1, 2) in the map and looking along the map's y axis."""

    def __init__(self, node):
        self.node = node
        self.tf = TransformBroadcaster(node)
        self.image = node.create_publisher(Image, "camera/image_raw", 10)
        self.info = node.create_publisher(CameraInfo, "camera/camera_info", 10)
        self.points = node.create_publisher(PointCloud2, "camera/points", 10)
        self.scan = node.create_publisher(LaserScan, "scan", 10)
        self.tracks, self.boxes = [], []
        node.create_subscription(PersonArray, "people/tracks", lambda m: self.tracks.append(m), 10)
        node.create_subscription(
            Detection2DArray, "people/detections", lambda m: self.boxes.append(m), 10
        )

    def transform(self, stamp, child, rotation):
        msg = TransformStamped()
        msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, "map", child
        t, r = msg.transform.translation, msg.transform.rotation
        t.x, t.y, t.z = 1.0, 2.0, HEIGHT
        r.x, r.y, r.z, r.w = rotation
        return msg

    def step(self, points, place=True):
        stamp = self.node.get_clock().now().to_msg()
        if place:
            half = math.pi / 4
            yaw = (0.0, 0.0, math.sin(half), math.cos(half))
            # The yaw times OPTICAL.
            s, c, (x, y, z, w) = math.sin(half), math.cos(half), OPTICAL
            optical = (c * x - s * y, c * y + s * x, c * z + s * w, c * w - s * z)
            self.tf.sendTransform(
                [
                    self.transform(stamp, "base_footprint", yaw),
                    self.transform(stamp, "camera_link", yaw),
                    self.transform(stamp, "lidar_link", yaw),
                    self.transform(stamp, "camera_optical_frame", optical),
                ]
            )
        info = CameraInfo(width=800, height=500)
        info.k = [FOCAL, 0.0, 400.0, 0.0, FOCAL, 250.0, 0.0, 0.0, 1.0]
        self.info.publish(info)
        self.points.publish(cloud(stamp, points))
        scan = LaserScan(angle_min=0.0, angle_increment=0.1, range_min=0.1, range_max=12.0)
        scan.header.stamp, scan.header.frame_id = stamp, "lidar_link"
        scan.ranges = [math.inf, 6.0]
        self.scan.publish(scan)
        image = Image(width=800, height=500, step=2400, encoding="rgb8", data=bytes(1200000))
        image.header.stamp, image.header.frame_id = stamp, "camera_optical_frame"
        self.image.publish(image)


@pytest.fixture
def world(monkeypatch):
    rclpy.init()
    detector = FakeDetector()
    monkeypatch.setattr(people.PeopleNode, "_load", lambda *_: detector)
    node, tester = people.PeopleNode(), rclpy.create_node("tester")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(tester)
    world = World(tester)
    world.detector, world.people = detector, node

    def run(seconds, **step):
        end, due = time.monotonic() + seconds, 0.0
        while time.monotonic() < end:
            if time.monotonic() >= due:
                world.step(**step)
                due = time.monotonic() + 0.1
            executor.spin_once(timeout_sec=0.02)

    world.run = run
    yield world
    executor.shutdown()
    rclpy.shutdown()


def test_a_person_in_the_image_becomes_a_track_on_the_map(world):
    points, box = person_at(2.5, 0.5, HEIGHT)
    world.detector.boxes = [box]
    world.run(3.0, points=points)
    last = world.tracks[-1]
    assert last.header.frame_id == "map"
    (person,) = last.people
    # 2.5 m ahead and 0.5 m to the left of a robot at (1, 2) that looks along y.
    assert person.pose.pose.position.x == pytest.approx(0.5, abs=0.1)
    assert person.pose.pose.position.y == pytest.approx(4.6, abs=0.1)
    assert math.hypot(person.twist.twist.linear.x, person.twist.twist.linear.y) < 0.1
    assert person.pose.covariance[0] > 0 and person.twist.covariance[7] > 0
    assert person.unseen == 0.0
    assert (last.robot.position.x, last.robot.position.y) == (1.0, 2.0)
    assert last.robot.orientation.z == pytest.approx(math.sin(math.pi / 4))
    detection = world.boxes[-1].detections[0]
    assert detection.results[0].hypothesis.class_id == "person"
    assert detection.bbox.size_x == pytest.approx(box.right - box.left, abs=0.01)
    # 5 Hz out of 10 images a second.
    assert 10 <= len(world.boxes) <= 17


def test_nobody_in_view_is_also_news(world):
    world.run(2.0, points=person_at(2.5, 0.5, HEIGHT)[0])
    assert world.tracks and all(not t.people for t in world.tracks)


def test_without_a_map_there_are_boxes_but_no_tracks(world):
    points, box = person_at(2.5, 0.5, HEIGHT)
    world.detector.boxes = [box]
    world.run(2.0, points=points, place=False)
    assert world.boxes and not world.tracks


def test_a_slow_rate_is_kept(world):
    world.people._period = 2.0
    world.run(3.0, points=person_at(2.5, 0.5, HEIGHT)[0])
    assert 1 <= len(world.boxes) <= 3
