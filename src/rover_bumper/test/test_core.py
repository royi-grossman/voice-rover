import math

from rover_bumper import core


def test_it_waits_backs_rests_and_then_marks():
    reaction = core.Reaction()
    assert reaction.bumped(10.0)
    assert not reaction.bumped(10.2)  # one bump, one reaction
    assert reaction.step(10.5) == (None, False)
    assert reaction.step(11.0) == (-core.BACK_SPEED, False)
    assert reaction.step(16.0) == (0.0, False)
    assert reaction.step(17.0) == (None, False)
    assert reaction.step(18.0) == (None, True)
    assert reaction.step(18.1) == (None, False)


def test_stop_ends_the_backing():
    reaction = core.Reaction()
    reaction.bumped(0.0)
    reaction.step(1.0)
    reaction.cancel()
    assert reaction.step(2.0) == (None, False)


def test_the_robot_is_outside_the_square_it_marks():
    # rover_zones refuses a keep-out zone the robot is in, with 0.4 m around it. The robot backs
    # 0.45 m, the place of the bump is then AHEAD in front of it.
    for degrees in range(0, 360, 15):
        x0, y0, x1, y1 = core.square((0.0, 0.0, math.radians(degrees)))
        assert not (x0 - 0.4 <= 0.0 <= x1 + 0.4 and y0 - 0.4 <= 0.0 <= y1 + 0.4), degrees
