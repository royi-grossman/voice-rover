import math

import pytest

from rover_benchmark import geometry
from rover_gazebo.layout import Box


def test_clearance_to_a_box_ahead():
    points = geometry.footprint_points(0.0, 0.0, 0.0)
    assert geometry.box_clearance(points, Box("b", 1.0, 0.0, 0.0, 0.5, 0.5, 1.0)) == pytest.approx(
        1.0 - 0.25 - geometry.HALF_LENGTH
    )


def test_rotating_the_robot_changes_the_clearance():
    wall = Box("wall", 0.5, 0.0, 0.0, 0.2, 4.0, 1.0)
    ahead = geometry.box_clearance(geometry.footprint_points(0, 0, 0), wall)
    sideways = geometry.box_clearance(geometry.footprint_points(0, 0, math.pi / 2), wall)
    assert sideways - ahead == pytest.approx(geometry.HALF_LENGTH - geometry.HALF_WIDTH)


def test_map_frame_is_relative_to_the_start_pose():
    start = {"x": 1.0, "y": 2.0, "yaw": math.pi / 2}
    x, y, yaw = geometry.to_map(start, 1.0, 5.0, math.pi / 2)
    assert (x, y, yaw) == pytest.approx((3.0, 0.0, 0.0))


def test_world_frame_is_the_inverse_of_the_map_frame():
    start = {"x": -10.0, "y": 2.0, "yaw": 0.7}
    x, y, _ = geometry.to_map(start, 3.0, -4.0)
    assert geometry.to_world(start, x, y) == pytest.approx((3.0, -4.0))
