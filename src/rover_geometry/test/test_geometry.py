import math

import numpy as np
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage

from rover_geometry import Mounts, cloud_xyz, mount, quaternion_matrix
from rover_interfaces.msg import CameraHead


def test_turns_and_chains_frames():
    half = math.sqrt(0.5)
    turn = quaternion_matrix(0.0, 0.0, half, half)
    np.testing.assert_allclose(turn @ [1, 0, 0], [0, 1, 0], atol=1e-12)
    static = {
        "camera": ("body", np.eye(3), np.array([1.0, 0.0, 0.0])),
        "body": ("base_footprint", turn, np.array([0.0, 0.0, 2.0])),
    }
    _, position = mount(static, "camera")
    np.testing.assert_allclose(position, [0, 1, 2], atol=1e-12)
    assert mount(static, "elsewhere") is None


def test_reads_a_cloud_and_drops_what_is_not_finite():
    fields = [
        PointField(name=n, offset=i * 4, datatype=PointField.FLOAT32, count=1)
        for i, n in enumerate("xyz")
    ]
    data = np.array([[1, 2, 3], [np.inf, 0, 0]], np.float32).tobytes()
    msg = PointCloud2(width=2, height=1, fields=fields, point_step=12, data=data)
    np.testing.assert_allclose(cloud_xyz(msg), [[1, 2, 3]])


class Listener:
    def create_subscription(self, *_):
        pass


def head(since: float, tilt: float, moving: bool = False) -> CameraHead:
    msg = CameraHead(moving=moving, tilt=tilt)
    msg.header.stamp.sec, msg.header.stamp.nanosec = int(since), round(since % 1 * 1e9)
    msg.pose.position.z = 1.15
    msg.pose.orientation.y, msg.pose.orientation.w = math.sin(tilt / 2), math.cos(tilt / 2)
    return msg


def test_a_picture_from_a_turning_camera_has_no_pose():
    mounts = Mounts(Listener())
    lens = TransformStamped(child_frame_id="camera_link")
    lens.header.frame_id = "camera_head_link"
    lens.transform.translation.x = 0.1
    lens.transform.rotation.w = 1.0
    mounts.on_static(TFMessage(transforms=[lens]))
    assert mounts.at("camera_link", 5.0) is None  # the head has not reported yet
    mounts.on_state(head(4.0, 0.0))
    np.testing.assert_allclose(mounts.at("camera_link", 5.0)[1], [0.1, 0, 1.15], atol=1e-9)
    mounts.on_state(head(6.0, 0.2, moving=True))
    assert mounts.at("camera_link", 6.5) is None
    mounts.on_state(head(7.0, math.pi / 2))
    assert mounts.at("camera_link", 6.9) is None  # taken before it came to rest
    turn, position = mounts.at("camera_link", 7.0)
    np.testing.assert_allclose(position, [0, 0, 1.05], atol=1e-9)
    np.testing.assert_allclose(turn @ [1, 0, 0], [0, 0, -1], atol=1e-9)
