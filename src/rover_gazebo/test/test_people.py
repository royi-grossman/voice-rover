import pytest

pytest.importorskip("gz.transport13")

from rover_gazebo.people_driver import Walker  # noqa: E402


def test_walker_turns_round_at_the_end_of_its_route():
    walker = Walker([(0, 0), (2, 0)], speed=0.5)
    assert walker.command(1.0, 0.0, 0.0) == (0.5, 0.0)
    forward, turn = walker.command(2.0, 0.0, 0.0)
    assert forward == 0.0 and abs(turn) > 1.0


def test_walker_waits_for_a_robot_in_its_way():
    walker = Walker([(0, 0), (5, 0)], speed=0.5)
    assert walker.command(1.0, 0.0, 0.0, robot=(1.5, 0.0))[0] == 0.0
    assert walker.command(1.0, 0.0, 0.0, robot=(0.5, 0.0))[0] == 0.5


def test_a_vehicle_does_not_swing_round_next_to_the_robot():
    vehicle = Walker([(0, 0), (2, 0)], speed=0.4, courtesy=1.6, sweeps=True)
    assert vehicle.command(2.0, 0.0, 0.0) == (0.0, 2.5)
    assert vehicle.command(2.0, 0.0, 0.0, robot=(2.0, 1.2)) == (0.0, 0.0)
    assert vehicle.command(2.0, 0.0, 0.0, robot=(2.0, 2.0)) == (0.0, 2.5)


def test_a_vehicle_stops_for_the_robot_at_a_greater_distance():
    vehicle = Walker([(0, 0), (5, 0)], speed=0.4, courtesy=1.6, sweeps=True)
    assert vehicle.command(1.0, 0.0, 0.0, robot=(2.5, 0.0))[0] == 0.0
    assert vehicle.command(1.0, 0.0, 0.0, robot=(-0.2, 0.0))[0] == 0.4
