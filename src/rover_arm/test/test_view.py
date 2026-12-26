"""What people are shown of the arm."""

import numpy as np
import pytest

from rover_arm import kinematics
from rover_arm.view import projection, thin

CAMERA = np.array([[280.0, 0, 400], [0, 280.0, 250], [0, 0, 1]])
# Camera axes (x right, y down, z ahead) in the robot's frame (x ahead, y left, z up).
AHEAD = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])
PLACE = np.array([0.2, 0.0, 0.44])


def pixel(xyz):
    u, v, w = projection(CAMERA, AHEAD, PLACE) @ np.array([*xyz, 1.0])
    return u / w, v / w


def test_a_point_straight_ahead_is_in_the_middle_of_the_picture():
    assert pixel((1.2, 0.0, 0.44)) == pytest.approx((400, 250))


def test_left_is_left_and_down_is_down():
    assert pixel((1.2, 0.5, 0.44)) == pytest.approx((260, 250))
    assert pixel((1.2, 0.0, 0.04)) == pytest.approx((400, 362))


def test_a_point_behind_the_camera_is_recognised_by_its_weight():
    assert (projection(CAMERA, AHEAD, PLACE) @ np.array([0.0, 0.0, 0.4, 1.0]))[2] < 0


def test_a_long_path_is_thinned_but_keeps_its_ends():
    path = list(range(1000))
    short = thin(path, 60)
    assert len(short) == 60 and short[0] == 0 and short[-1] == 999
    assert thin(path[:10], 60) == path[:10]


@pytest.mark.parametrize("roll", [0.0, 0.9, -2.0])
def test_the_links_have_the_lengths_of_the_arm(roll):
    joints = list(kinematics.reach_down(0.5, 0.1, 0.2, 0.3))
    joints[3] = roll  # the planner may turn the forearm on the way
    points = np.array(kinematics.links(joints))
    lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    assert lengths == pytest.approx([kinematics.UPPER, kinematics.FOREARM, kinematics.TOOL])
    if not roll:
        assert points[-1] == pytest.approx([0.5, 0.1, 0.2])
