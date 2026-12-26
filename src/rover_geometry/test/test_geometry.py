import math

import numpy as np
from sensor_msgs.msg import PointCloud2, PointField

from rover_geometry import cloud_xyz, mount, quaternion_matrix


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
