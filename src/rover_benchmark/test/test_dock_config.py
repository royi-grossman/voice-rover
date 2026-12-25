"""The dock offset that the robot knows and the plates that the simulator lays must agree."""

from pathlib import Path

import numpy as np
import pytest
import yaml

SRC = Path(__file__).parents[2]
PLACES = yaml.safe_load((SRC / "rover_places/config/places.yaml").read_text())
WORLD = yaml.safe_load((SRC / "rover_gazebo/config/warehouse.yaml").read_text())
BATTERY = yaml.safe_load((SRC / "rover_gazebo/config/battery.yaml").read_text())


@pytest.mark.parametrize("face", [1, -1])
def test_a_plate_lies_where_the_robot_expects_it(face):
    params = PLACES["places"]["ros__parameters"]
    x, y, yaw = next(s["pose"] for s in WORLD["signs"] if s["id"] == params["dock_tag"])
    normal = face * np.array([np.cos(yaw), np.sin(yaw)])
    # The sign sticks out of the west wall, so the open side is east.
    expected = np.array([x, y]) + params["dock_distance"] * normal
    expected = expected + params["dock_side"] * np.array([1.0, 0.0])
    offsets = {
        c["name"]: (np.hypot(*(np.array(c["pose"][:2]) - expected)), c["pose"][2])
        for c in WORLD["chargers"]
    }
    distance, heading = min(offsets.values())
    contact = BATTERY["battery"]["ros__parameters"]["contact_radius"]
    assert distance < contact / 2, offsets
    assert np.cos(heading) * normal[0] + np.sin(heading) * normal[1] == pytest.approx(-1, abs=1e-3)
