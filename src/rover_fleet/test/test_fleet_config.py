"""Where the robots of the fleet are switched on."""

import itertools
import math
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

from rover_fleet.orders import CALLED
from rover_gazebo import layout as layout_lib

FLEET = yaml.safe_load((Path(__file__).parents[1] / "config/fleet.yaml").read_text())
APART = 1.9  # m between two starts: each turns on the spot before it drives
FREE = 0.9  # m from the middle of a robot to everything that stands there


@pytest.mark.parametrize("hall", FLEET)
def test_every_robot_has_room_where_it_starts(hall):
    share = Path(get_package_share_directory("rover_gazebo"))
    layout = layout_lib.load(layout_lib.find(hall, share))
    things = layout_lib.all_boxes(layout) + layout_lib.sign_boxes(layout)
    starts = [(s["x"], s["y"]) for s in FLEET[hall].values()]
    assert all(math.dist(a, b) >= APART for a, b in itertools.combinations(starts, 2))
    assert all(thing.distance(*start) >= FREE for thing in things for start in starts)


def test_four_robots_fit_the_large_hall():
    assert tuple(FLEET["warehouse_large"]) == CALLED
