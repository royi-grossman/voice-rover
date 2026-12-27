"""The sensors of the URDF, the views of the camera head and what the comments promise."""

import math
import subprocess
import xml.etree.ElementTree as ElementTree
from pathlib import Path

import pytest
import yaml

SRC = Path(__file__).parents[2]
URDF = SRC / "rover_description/urdf/rover.urdf.xacro"
CONFIG = yaml.safe_load((SRC / "rover_sensors/config/sensors.yaml").read_text())
VIEWS = CONFIG["/**/camera_head"]["ros__parameters"]["views"]
FRONT = 0.285  # m, the bumper


@pytest.fixture(scope="module")
def model() -> ElementTree.Element:
    text = subprocess.check_output(["xacro", str(URDF), "arm:=true"], text=True)
    return ElementTree.fromstring(text)


def origin(model, joint: str) -> list[float]:
    return [float(v) for v in model.find(f"joint[@name='{joint}']/origin").get("xyz").split()]


def camera(model, tilt: float):
    """Position above the floor, and half the picture's height as an angle."""
    chain = [origin(model, j) for j in ("base_joint", "mast_joint", "camera_tilt_joint")]
    x, _, z = (sum(axis) for axis in zip(*chain, strict=True))
    lens = origin(model, "camera_joint")[0]
    for name in ("color", "depth"):
        sensor = model.find(f".//sensor[@name='{name}']/camera")
        wide = float(sensor.find("horizontal_fov").text)
        size = sensor.find("image")
        ratio = int(size.find("height").text) / int(size.find("width").text)
        half = math.atan(math.tan(wide / 2) * ratio)
        yield x + lens * math.cos(tilt), z - lens * math.sin(tilt), half


def test_the_head_starts_in_the_driving_view(model):
    joint = model.find("ros2_control[@name='head']/joint")
    assert joint.get("name") == "camera_tilt_joint"
    assert joint.find("command_interface").get("name") == "position"
    start = joint.find("state_interface[@name='position']/param").text
    assert float(start) == pytest.approx(VIEWS["driving"], abs=0.0005)
    limit = model.find("joint[@name='camera_tilt_joint']/limit")
    for tilt in VIEWS.values():
        assert float(limit.get("lower")) < tilt < float(limit.get("upper"))


def test_driving_shows_heads_and_pallets(model):
    tilt = VIEWS["driving"]
    for x, z, half in camera(model, tilt):
        assert z + (2.0 - x) * math.tan(half - tilt) > 1.85  # a head 2 m away
        assert x + (z - 0.14) / math.tan(half + tilt) < FRONT + 0.40  # the top of a pallet


def test_down_shows_the_floor_from_the_bumper_on(model):
    tilt = VIEWS["down"]
    for x, z, half in camera(model, tilt):
        assert x + z / math.tan(half + tilt) < FRONT + 0.01


def test_each_lidar_looks_past_the_body(model):
    """Nothing of the body in its plane but the core, and that inside the quarter it leaves out."""
    height = origin(model, "lidar_front_joint")[2]
    reached = []
    for part in model.find("link[@name='base_link']").findall("collision"):
        z = float(part.find("origin").get("xyz").split()[2])
        size = [float(v) for v in part.find("geometry/box").get("size").split()]
        if abs(z - height) < size[2] / 2 + 0.02:
            reached.append(size)
    assert len(reached) == 1
    for name, sign in (("front", 1), ("rear", -1)):
        x, y, _ = origin(model, f"lidar_{name}_joint")
        turn = model.find(f"joint[@name='lidar_{name}_joint']/origin").get("rpy").split()[2]
        half = float(model.find(f".//sensor[@name='lidar_{name}']//max_angle").text)
        for cx in (-0.5, 0.5):
            for cy in (-0.5, 0.5):
                towards = math.atan2(cy * reached[0][1] - y, cx * reached[0][0] - x)
                off = abs(math.remainder(towards - float(turn), math.tau))
                assert off > half, f"{name} sees the core"
        assert x * sign > 0 and y * sign > 0
