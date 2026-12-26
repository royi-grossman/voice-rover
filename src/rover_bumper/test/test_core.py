import math

from rover_bumper import core


def test_it_waits_backs_and_then_marks():
    reaction = core.Reaction()
    assert reaction.bumped(10.0)
    assert not reaction.bumped(10.2)  # one bump, one reaction
    assert reaction.step(10.5) == (None, False)
    assert reaction.step(11.0) == (-core.BACK_SPEED, False)
    assert reaction.step(21.0) == (0.0, True)
    assert reaction.step(21.1) == (None, False)


def test_stop_ends_the_backing():
    reaction = core.Reaction()
    reaction.bumped(0.0)
    reaction.step(1.0)
    reaction.cancel()
    assert reaction.step(2.0) == (None, False)


def test_the_robot_is_outside_the_square_it_marks():
    # rover_zones refuses a keep-out zone the robot is in, with 0.4 m around it. The robot backs
    # a metre from where it ran into something, and may believe it is 0.5 m less far.
    for degrees in range(0, 360, 15):
        yaw = math.radians(degrees)
        x0, y0, x1, y1 = core.square((0.0, 0.0, yaw))
        x, y = -0.45 * math.cos(yaw), -0.45 * math.sin(yaw)
        assert not (x0 - 0.4 <= x <= x1 + 0.4 and y0 - 0.4 <= y <= y1 + 0.4), degrees
