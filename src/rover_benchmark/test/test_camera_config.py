"""The explorer plans with the field of view that the robot's camera really has."""

import re
from pathlib import Path

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory


def test_explorer_knows_the_field_of_view():
    urdf = Path(get_package_share_directory("rover_description")) / "urdf/sensors.xacro"
    colour = urdf.read_text().split('<sensor name="color"')[1]
    fov = float(re.search(r"<horizontal_fov>([\d.]+)<", colour).group(1))
    config = Path(get_package_share_directory("rover_explore")) / "config/explorer.yaml"
    explorer = yaml.safe_load(config.read_text())["explorer"]["ros__parameters"]
    assert explorer["camera_fov"] == pytest.approx(fov)
