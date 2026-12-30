"""How close the arm comes to standing boxes."""

import math

import numpy as np
import pytest

from rover_arm import kinematics, shape
from rover_arm.approach import Pose
from rover_benchmark import pile_check, room

BOX = (0.09, 0.09, 0.12)


def test_room_is_to_the_side_or_upwards_whichever_is_larger():
    robot, joints = Pose(1.0, 2.0, 0.5), kinematics.reach_down(0.6, 0.0, 0.5)
    moving = room.parts(joints, robot)
    moving[[name != "hand" for name in shape.NAMES], 5] = 9.0  # far above everything
    below = ("a", *robot.out(0.6, 0.0), 0.5, BOX)
    assert room.least(moving, [(*below, 0.42)])[0] == pytest.approx(0.08)
    beside = ("a", *robot.out(0.6, 0.2), 0.5, BOX, 0.6)
    assert room.least(moving, [beside])[0] == pytest.approx(0.2 - 0.04 - 0.045)
    assert room.least(moving, [(*below, 0.51)])[0] < 0  # in it
    far, part, name = room.least(moving, [beside, ("b", *below[1:], 0.42)])
    assert (part, name) == ("hand", "b")
    assert room.least(room.parts(joints, robot), [beside], cable=True)[1].startswith("cable")
    x, y = robot.out(0.6, 0.1)
    held = np.vstack((moving, room.carried(x, y, 0.38, 0.5, BOX)))
    assert room.least(held, [beside])[:2] == (pytest.approx(0.01), "carried")


def test_turned_boxes_are_nearer_with_their_corners():
    one = room.carried(0, 0, 0, 0, BOX)
    for turn in (math.pi / 4, 3 * math.pi / 4):
        far = room.least(one, [("a", 0.2, 0, turn, BOX, 0.12)])[0]
        assert far == pytest.approx(0.2 - 0.045 - 0.045 * math.sqrt(2))


def test_the_square_is_before_the_sign_and_looks_at_it():
    layout = {"signs": [{"name": "area b", "pose": [1.0, -7.98, math.pi / 2]}]}
    square = pile_check.square(layout)
    assert (square.x, square.y) == pytest.approx((1.0, -7.43))
    assert square.out(0.55, 0.0) == pytest.approx((1.0, -7.98))


def test_only_boxes_that_moved_are_named():
    old = {"a": (0.0, 0.0, 0.1, 0.0, 0.0), "b": (1.0, 0.0, 0.1, 0.0, 0.0)}
    new = {"a": (0.0, 0.0005, 0.1, 0.0, 0.0), "b": (1.0, 0.2, 0.1, 0.5, 0.0)}
    assert pile_check.moved(old, new) == {"b": [200.0, 28.6]}
