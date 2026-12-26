import math

import numpy as np
import pytest

from rover_engineering import core


def test_the_stamp_is_read_without_unpacking_the_message():
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import LaserScan

    scan = LaserScan(ranges=[1.0] * 540)
    scan.header.stamp.sec, scan.header.stamp.nanosec = 12, 250_000_000
    scan.header.frame_id = "lidar_link"
    assert core.stamp_of(serialize_message(scan)) == pytest.approx(12.25)


def test_rate_and_age():
    stream = core.Stream()
    assert stream.age(5.0) == -1 and stream.rate(5.0) == 0
    for i in range(30):
        stream.add(10 + i * 0.1)
    assert stream.rate(12.95) == pytest.approx(10)
    assert stream.age(12.95) == pytest.approx(0.05)


def test_a_stream_that_falls_silent_loses_its_rate():
    stream = core.Stream()
    for i in range(30):
        stream.add(10 + i * 0.1)
    assert stream.rate(14.9) == pytest.approx(1)
    assert stream.rate(20.0) == 0


def test_a_new_run_starts_again():
    stream = core.Stream()
    stream.add(100.0)
    stream.add(0.5)
    assert stream.age(1.0) == pytest.approx(0.5)


def test_candidates_are_split_and_thinned():
    points = np.arange(2 * 105).reshape(-1, 2)
    motions = core.split(points, 10)
    assert motions.shape == (10, 10, 2) and motions[1, 0].tolist() == [20, 21]
    few = core.spread(motions, 4)
    assert len(few) == 4 and few[-1, 0].tolist() == motions[-1, 0].tolist()
    assert core.split(points, 0).shape[0] == 0


def test_a_point_ahead_is_in_the_middle_of_the_picture():
    """Camera 0.2 m ahead and 0.4 m up on a body that is itself 0.1 m up, looking ahead."""
    optical = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])
    parents = {
        "camera": ("body", optical, np.array([0.2, 0, 0.4])),
        "body": ("base", np.eye(3), np.array([0, 0, 0.1])),
    }
    turn, at = core.chain(parents, "camera", "base")
    assert at == pytest.approx([0.2, 0, 0.5])
    p = core.projection([280, 0, 400, 0, 280, 250, 0, 0, 1], turn, at)
    u, v, w = p @ np.array([1.2, 0.5, 0.5, 1])
    assert (u / w, v / w) == pytest.approx((260, 250))
    assert core.chain(parents, "camera", "elsewhere") is None


def test_rotation():
    half = math.pi / 4
    turn = core.rotation(0, 0, math.sin(half), math.cos(half))
    assert turn @ np.array([1, 0, 0]) == pytest.approx([0, 1, 0])
