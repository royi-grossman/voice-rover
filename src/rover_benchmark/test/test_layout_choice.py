"""The hall is chosen with one argument or variable, and nothing changes for those who set none."""

import re
from pathlib import Path

import pytest
import yaml

from rover_benchmark.nav_check import GOALS
from rover_benchmark.scenario import VARIANTS
from rover_gazebo import layout as layout_lib

ROOT = Path(__file__).resolve().parents[3]


@pytest.mark.parametrize(
    "path", ["rover_bringup/launch/rover.launch.py", "rover_gazebo/launch/sim.launch.py"]
)
def test_the_launch_files_default_to_the_current_warehouse(path):
    text = (ROOT / "src" / path).read_text()
    declared = re.search(r'DeclareLaunchArgument\(\s*"layout",\s*default_value="(\w+)"', text)
    assert declared[1] == "warehouse"


def test_the_demo_takes_the_layout_from_the_environment():
    demo = yaml.safe_load((ROOT / "compose.yaml").read_text())["services"]["demo"]
    assert demo["environment"]["LAYOUT"] == "${LAYOUT:-warehouse}"
    assert "layout:=$$LAYOUT" in demo["command"]


@pytest.mark.parametrize("number,variant", enumerate(VARIANTS))
def test_every_scenario_asks_for_signs_its_hall_has(number, variant):
    name = variant.get("layout", "warehouse")
    assert name in GOALS
    layout = layout_lib.load(layout_lib.find(name, ROOT / "src/rover_gazebo"))
    assert {variant["first"], variant["second"]} <= {s["name"] for s in layout["signs"]}
    assert (name == "warehouse") == (number < 5)
