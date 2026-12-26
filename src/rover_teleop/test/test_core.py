from rover_teleop import core


def test_limits_the_speed_and_refuses_nonsense():
    manual = core.Manual()
    manual.wish(5.0, -9.0, 0.0)
    assert manual.command(0.0) == (core.FORWARD, -core.TURN)
    manual.wish(-5.0, float("nan"), 0.1)
    assert manual.command(0.1) == (-core.BACKWARD, 0.0)


def test_stands_when_the_input_goes_silent_and_then_says_nothing():
    manual = core.Manual()
    manual.wish(0.3, 0.0, 0.0)
    assert manual.command(0.3) == (0.3, 0.0)
    assert manual.command(0.5) == (0.0, 0.0)
    assert manual.command(2.0) is None


def test_silent_until_somebody_drives():
    assert core.Manual().command(0.0) is None


def test_takes_the_wheel_once_per_press():
    manual = core.Manual()
    assert manual.wish(0.3, 0.0, 0.0)
    assert not manual.wish(0.3, 0.0, 0.1)
    manual.wish(0.0, 0.0, 0.2)
    assert manual.wish(0.3, 0.0, 0.3)


def test_stop_holds_until_the_operator_lets_go():
    manual = core.Manual()
    manual.wish(0.3, 0.0, 0.0)
    manual.stop()
    assert not manual.wish(0.3, 0.0, 0.1)
    assert manual.command(0.1) in (None, (0.0, 0.0))
    manual.wish(0.0, 0.0, 0.2)
    assert manual.wish(0.3, 0.0, 0.3)
