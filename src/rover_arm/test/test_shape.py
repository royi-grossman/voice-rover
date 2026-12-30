"""How thick the arm is taken to be."""

import json
import math
import struct
from pathlib import Path

import numpy as np
import pytest

from rover_arm import kinematics, shape

MESHES = Path(__file__).parents[2] / "rover_description/meshes"


def bounds(name: str) -> np.ndarray:
    """Lowest and highest x, y, z of a mesh."""
    path = MESHES / f"{name}.glb"
    if not path.exists():
        lines = (MESHES / f"{name}.obj").read_text().splitlines()
        points = np.array([line.split()[1:4] for line in lines if line.startswith("v ")], float)
        return np.array((points.min(axis=0), points.max(axis=0)))
    data = path.read_bytes()
    scene = json.loads(data[20 : 20 + struct.unpack("<I", data[12:16])[0]])
    parts = [p["attributes"]["POSITION"] for m in scene["meshes"] for p in m["primitives"]]
    parts = [scene["accessors"][i] for i in parts]
    return np.array(
        (np.min([p["min"] for p in parts], axis=0), np.max([p["max"] for p in parts], axis=0))
    )


@pytest.mark.parametrize("number, name", enumerate(("upper", "forearm", "roll", "wrist")))
def test_every_link_and_its_cable_are_as_thick_as_their_meshes(number, name):
    for cable, mesh in ((False, f"arm_{name}"), (True, f"arm_cable_{name}")):
        pieces = np.array([p for p in shape.LINKS[number] if (p[4] == shape.CABLE) == cable])
        low, high = bounds(mesh)
        assert pieces[:, 0].min() <= low[2] + 1e-3 and pieces[:, 1].max() >= high[2] - 1e-3
        assert -1e-4 <= low[0] - pieces[:, 2].min() < 2e-3
        assert -1e-4 <= pieces[:, 4].max() - high[1] < 1e-3
        if not cable:
            assert -1e-4 <= pieces[:, 3].max() - high[0] < 1e-3


def test_the_hand_and_the_camera_at_it():
    low, high = bounds("hand_plate")
    hand, camera = shape.HAND
    assert (hand[0], hand[1], hand[2]) == pytest.approx((low[0], high[0], high[1]))
    # 0.066 m from the middle, 0.012 m below the flange, tilted by 20 degrees: see sensors.xacro
    tilt = math.radians(20)
    low, high = bounds("wrist_camera")
    corners = [(x, z) for x in (low[0], high[0]) for z in (low[2], high[2])]
    out = [0.066 + math.cos(tilt) * abs(z) - math.sin(tilt) * x for x, z in corners]
    assert 0 <= -camera[0] - max(out) + 0.005 < 0.01
    assert camera[2] >= high[1]


def test_the_camera_is_on_the_side_of_the_robot_and_turns_with_the_hand():
    for yaw in (0.0, 0.6):
        rows = shape.outline(kinematics.reach_down(0.8, 0.0, 0.3, yaw))
        x, y, _, _, turn, low = rows[shape.NAMES.index("camera")]
        assert (x, y) == pytest.approx((0.8 - 0.056 * math.cos(yaw), -0.056 * math.sin(yaw)))
        assert (turn, low) == (pytest.approx(yaw), pytest.approx(0.32))
