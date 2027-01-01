import math

import pytest

from rover_fleet.orders import To, address, nearest, path_length, spoken_name


@pytest.mark.parametrize(
    ("text", "robot", "rest"),
    [
        ("Robot two, go to area B.", "robot_2", "go to area B."),
        ("robot one go home", "robot_1", "go home"),
        ("Hey rover number 2, pause", "robot_2", "pause"),
        ("robot to go to area B", "robot_2", "go to area B"),
        ("Robot too, stop.", "robot_2", "stop."),
        ("send robot two to area C", "robot_2", "go to area C"),
        ("Send a robot to area C.", To.ANYBODY, "go to area C."),
        ("go to area C", To.ANYBODY, "go to area C"),
        ("both robots, go home", To.EVERYBODY, "go home"),
        ("all robots pause", To.EVERYBODY, "pause"),
        ("robots are nice", To.ANYBODY, "robots are nice"),
        ("robot three, go home", "robot_3", "go home"),
        ("send robot 4 to area C", "robot_4", "go to area C"),
        ("robot five, go home", To.ANYBODY, "robot five, go home"),
    ],
)
def test_address(text, robot, rest):
    assert address(text) == (robot, rest)


def test_nearest():
    assert nearest({"robot_1": 9.0, "robot_2": 4.0}) == "robot_2"
    assert nearest({"robot_2": 4.0, "robot_1": 4.0}) == "robot_1"
    assert nearest({"robot_1": math.inf, "robot_2": 30.0}) == "robot_2"
    assert nearest({"robot_1": math.inf}) is None


def test_names_and_lengths():
    assert spoken_name("robot_2") == "robot two"
    assert path_length([(0, 0), (3, 4), (3, 5)]) == 6.0
