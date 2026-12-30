"""The real apriltag_ros node looking at a rendered sign, feeding the real places node.

This pins down what the fakes assume: TF frame names, the timing of detections and transforms,
and which way the tag's normal points.
"""

import math
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster

from rover_interfaces.msg import PlaceArray

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
CONFIG = Path(__file__).parents[1] / "config"
# The colour camera of rover_description, and a sign of rover_gazebo.
WIDTH, HEIGHT, FOV = 800, 500, 1.92
FOCAL = WIDTH / 2 / math.tan(FOV / 2)
PLATE, TAG_ID = 0.40, 2
CAMERA = np.array([1.5, 0.0, 0.44])
TAG = np.array([3.0, 0.0, 0.44])
# The sign is turned 30 degrees, so that a mirrored or reversed normal would be noticed.
NORMAL = np.array([-math.cos(0.52), math.sin(0.52), 0.0])


def render():
    """What a camera at CAMERA looking along +x sees: a white plate with the tag on grey."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    plate = np.full((500, 500), 255, np.uint8)
    plate[50:450, 50:450] = cv2.aruco.drawMarker(dictionary, TAG_ID, 400)  # OpenCV 4.6 API
    up = np.array([0.0, 0.0, 1.0])
    right = np.cross(-NORMAL, up)
    corners = []
    for x, y in ((-1, 1), (1, 1), (1, -1), (-1, -1)):
        world = TAG + PLATE / 2 * (x * right + y * up) - CAMERA
        optical = (-world[1], -world[2], world[0])
        corners.append(
            (
                FOCAL * optical[0] / optical[2] + WIDTH / 2,
                FOCAL * optical[1] / optical[2] + HEIGHT / 2,
            )
        )
    source = np.float32([(0, 0), (500, 0), (500, 500), (0, 500)])
    warp = cv2.getPerspectiveTransform(source, np.float32(corners))
    return cv2.warpPerspective(
        plate, warp, (WIDTH, HEIGHT), borderMode=cv2.BORDER_CONSTANT, borderValue=128
    )


class Camera(Node):
    def __init__(self):
        super().__init__("camera")
        self.places = {}
        self.pixels = render().tobytes()
        self.image = self.create_publisher(Image, "camera/image_raw", qos_profile_sensor_data)
        self.info = self.create_publisher(CameraInfo, "camera/camera_info", qos_profile_sensor_data)
        self.map = self.create_publisher(OccupancyGrid, "map", LATCHED)
        self.create_subscription(PlaceArray, "places", self._on_places, LATCHED)
        self.tf = StaticTransformBroadcaster(self)
        pose = TransformStamped()
        pose.header.frame_id, pose.child_frame_id = "map", "camera_optical_frame"
        t, q = pose.transform.translation, pose.transform.rotation
        t.x, t.y, t.z = (float(v) for v in CAMERA)
        q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
        self.tf.sendTransform(pose)
        grid = OccupancyGrid()
        grid.info.resolution, grid.info.width, grid.info.height = 0.1, 100, 100
        grid.info.origin.position.x = grid.info.origin.position.y = -5.0
        grid.data = [0] * 10000
        self.map.publish(grid)
        self.create_timer(0.2, self._shoot)

    def _on_places(self, message):
        self.places = {place.name: place for place in message.places}

    def _shoot(self):
        stamp = self.get_clock().now().to_msg()
        image = Image(width=WIDTH, height=HEIGHT, encoding="mono8", step=WIDTH)
        image.header.stamp, image.header.frame_id = stamp, "camera_optical_frame"
        image.data = self.pixels
        info = CameraInfo(header=image.header, width=WIDTH, height=HEIGHT)
        info.p = [FOCAL, 0.0, WIDTH / 2, 0.0, 0.0, FOCAL, HEIGHT / 2, 0.0, 0.0, 0.0, 1.0, 0.0]
        info.k = [FOCAL, 0.0, WIDTH / 2, 0.0, FOCAL, HEIGHT / 2, 0.0, 0.0, 1.0]
        self.info.publish(info)
        self.image.publish(image)


def run(package, executable, *arguments):
    binary = Path(get_package_prefix(package)) / "lib" / package / executable
    return subprocess.Popen([str(binary), "--ros-args", *arguments])


@pytest.fixture
def camera():
    rclpy.init()
    node = Camera()  # first: an error here must not leave the nodes running
    processes = [
        run(
            "apriltag_ros",
            "apriltag_node",
            "-r",
            "__node:=apriltag",
            "-r",
            "image_rect:=/camera/image_raw",
            "-r",
            "camera_info:=/camera/camera_info",
            "--params-file",
            str(CONFIG / "apriltag.yaml"),
        ),  # fmt: skip
        run("rover_places", "places", "--params-file", str(CONFIG / "places.yaml")),
    ]
    yield node
    node.destroy_node()
    rclpy.shutdown()
    for process in processes:
        process.terminate()
        process.wait(timeout=10)


def test_a_seen_sign_becomes_a_place_in_front_of_it(camera):
    deadline = time.monotonic() + 30.0
    while "area B" not in camera.places:
        assert time.monotonic() < deadline, f"places={list(camera.places)}"
        rclpy.spin_once(camera, timeout_sec=0.05)
    pose = camera.places["area B"].pose
    expected = TAG + 1.2 * NORMAL  # before the square for boxes
    assert (pose.position.x, pose.position.y) == pytest.approx(tuple(expected[:2]), abs=0.12)
    yaw = 2 * math.atan2(pose.orientation.z, pose.orientation.w)
    assert yaw == pytest.approx(math.atan2(-NORMAL[1], -NORMAL[0]), abs=0.15)
