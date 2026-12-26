import pytest

Watchdog = pytest.importorskip("rover_gazebo.motor_drive").Watchdog


def test_stops_once_after_the_last_command():
    watchdog = Watchdog(0.5)
    assert not watchdog.expired(9.0)  # nothing has been commanded yet
    watchdog.command(0.4, 0.0, 10.0)
    watchdog.command(0.4, 0.0, 10.4)
    assert not watchdog.expired(10.8)
    assert watchdog.expired(10.95)
    assert not watchdog.expired(15.0)
    watchdog.command(0.0, 0.3, 16.0)
    assert not watchdog.expired(16.4)
    assert watchdog.expired(16.6)


def test_a_standing_robot_is_left_alone():
    watchdog = Watchdog(0.5)
    watchdog.command(0.4, 0.0, 10.0)
    watchdog.command(0.0, 0.0, 10.1)
    assert not watchdog.expired(20.0)
