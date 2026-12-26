import math

import pytest

from rover_bumper import core


def test_it_waits_then_backs_then_marks_the_spot():
    reaction = core.Reaction()
    assert reaction.bumped(10.0, (1.0, 2.0, math.pi / 2))
    assert not reaction.bumped(10.2, (1.0, 2.0, 0.0))  # one bump, one reaction
    assert reaction.step(10.5) == (None, None)
    assert reaction.step(11.0) == (-core.BACK_SPEED, None)
    speed, square = reaction.step(16.1)
    assert speed == 0.0
    assert square == pytest.approx((0.75, 2.2, 1.25, 2.7))
    assert reaction.step(16.2) == (None, None)


def test_stop_ends_the_backing():
    reaction = core.Reaction()
    reaction.bumped(0.0, None)
    reaction.step(1.0)
    reaction.cancel()
    assert reaction.step(2.0) == (None, None)


def test_without_a_pose_nothing_is_marked():
    reaction = core.Reaction()
    reaction.bumped(0.0, None)
    reaction.step(1.0)
    assert reaction.step(7.0) == (0.0, None)


def test_the_robot_is_outside_the_square_when_it_is_marked():
    # rover_zones refuses a keep-out zone the robot is in, with 0.4 m around it.
    back = core.BACK_SPEED * core.BACK_TIME
    for degrees in range(0, 360, 15):
        reaction = core.Reaction()
        yaw = math.radians(degrees)
        reaction.bumped(0.0, (0.0, 0.0, yaw))
        reaction.step(core.PAUSE)
        _, (x0, y0, x1, y1) = reaction.step(core.PAUSE + core.BACK_TIME + 0.1)
        x, y = -back * math.cos(yaw), -back * math.sin(yaw)
        assert not (x0 - 0.4 <= x <= x1 + 0.4 and y0 - 0.4 <= y <= y1 + 0.4), degrees
