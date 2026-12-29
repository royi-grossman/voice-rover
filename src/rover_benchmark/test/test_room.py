"""How close the arm comes to standing boxes."""

import math

import pytest

from rover_arm import kinematics
from rover_arm.approach import Pose
from rover_benchmark import pile_check, room

BOX = (0.09, 0.09, 0.12)


def test_room_is_to_the_side_or_upwards_whichever_is_larger():
    robot, joints = Pose(1.0, 2.0, 0.5), kinematics.reach_down(0.6, 0.0, 0.5)
    moving = room.parts(joints, robot)[:1]  # the hand
    below = room.corners(*robot.out(0.6, 0.0), 0.5, BOX)
    assert room.room(moving, [("a", below, 0.42)])[0] == pytest.approx(0.08)
    beside = room.corners(*robot.out(0.6, 0.2), 0.5, BOX)
    assert room.room(moving, [("a", beside, 0.6)])[0] == pytest.approx(0.2 - 0.04 - 0.045)
    assert room.room(moving, [("a", below, 0.51)])[0] < 0  # in it
    far, part, name = room.room(moving, [("a", beside, 0.6), ("b", below, 0.42)])
    assert (part, name) == ("hand", "b")


def test_turned_boxes_are_nearer_with_their_corners():
    one, other = room.corners(0, 0, 0, BOX), room.corners(0.2, 0, math.pi / 4, BOX)
    assert room.apart(one, other) == pytest.approx(0.2 - 0.045 - 0.045 * math.sqrt(2))


def test_the_square_behind_a_sign_faces_the_other_way():
    front, back = (pile_check.before([1.0, -7.75, 0.0], side) for side in (False, True))
    assert (front.x, back.x) == pytest.approx((0.45, 1.55))
    assert back.out(0.55, 0.0) == pytest.approx((1.0, -7.75)) == front.out(0.55, 0.0)
    assert pile_check.board([1.0, -7.75, 0.0])["pose"][0] == pytest.approx(0.94)


def test_only_boxes_that_moved_are_named():
    old = {"a": (0.0, 0.0, 0.1, 0.0, 0.0), "b": (1.0, 0.0, 0.1, 0.0, 0.0)}
    new = {"a": (0.0, 0.0005, 0.1, 0.0, 0.0), "b": (1.0, 0.2, 0.1, 0.5, 0.0)}
    assert pile_check.moved(old, new) == {"b": [200.0, 28.6]}
