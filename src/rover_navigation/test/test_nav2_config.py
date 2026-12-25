"""A costmap says nothing about points it drops, so what the sensors see is checked here."""

from pathlib import Path

import pytest
import yaml

CONFIG = Path(__file__).parents[1] / "config/nav2.yaml"
LIDAR_HEIGHT = 0.26  # m above the floor, see rover_description/urdf/sensors.xacro


def lidar_sources(costmap: str) -> dict:
    """The laser scans that a costmap uses, each with the limit of its layer and its own values."""
    parameters = yaml.safe_load(CONFIG.read_text())[costmap][costmap]["ros__parameters"]
    layers = [parameters[name] for name in parameters["plugins"]]
    return {
        name: (layer.get("max_obstacle_height", 2.0), layer[name])
        for layer in layers
        for name in layer.get("observation_sources", "").split()
        if layer[name]["data_type"] == "LaserScan"
    }


@pytest.mark.parametrize("costmap", ["local_costmap", "global_costmap"])
def test_the_costmap_uses_what_the_lidar_sees(costmap: str) -> None:
    sources = lidar_sources(costmap)
    assert sources, "no lidar at all"
    for name, (layer_limit, source) in sources.items():
        # Nav2's default for a source is 0 for both.
        lowest, highest = (source.get(f"{end}_obstacle_height", 0.0) for end in ("min", "max"))
        assert lowest <= LIDAR_HEIGHT < min(highest, layer_limit), f"{name} drops every point"
        assert source.get("marking", True) and source.get("clearing", False), name
