"""The demo of compose.yaml: what it passes to the launch file, with and without a GPU."""

import re
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]


def demo(name: str) -> dict:
    return yaml.safe_load((ROOT / name).read_text())["services"]["demo"]


def test_every_launch_argument_of_the_demo_is_declared():
    launch = (ROOT / "src/rover_bringup/launch/rover.launch.py").read_text()
    arguments = re.findall(r"(\w+):=", demo("compose.yaml")["command"])
    assert {"world_quality", "chase_view"} <= set(arguments)
    for name in arguments:
        assert re.search(rf'DeclareLaunchArgument\(\s*"{name}"', launch), name


@pytest.mark.parametrize("name,quality", [("compose.yaml", "low"), ("compose.gpu.yaml", "high")])
def test_the_world_is_detailed_only_with_a_gpu(name, quality):
    assert demo(name)["environment"]["WORLD_QUALITY"] == f"${{WORLD_QUALITY:-{quality}}}"


def test_the_gpu_override_keeps_the_driver_settings():
    assert demo("compose.gpu.yaml")["environment"]["GALLIUM_DRIVER"] == "d3d12"
