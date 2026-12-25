"""Loop closure must not be able to mistake one rack aisle for the next."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

from rover_benchmark.sim import load_layout


def test_loop_search_window_does_not_reach_the_next_aisle():
    config = Path(get_package_share_directory("rover_navigation")) / "config/slam.yaml"
    slam = yaml.safe_load(config.read_text())["slam_toolbox"]["ros__parameters"]
    columns = sorted(b["pose"][0] for b in load_layout()["racks"] if b["name"].startswith("rack_"))
    spacing = min(right - left for left, right in zip(columns, columns[1:], strict=False))
    reach = slam["loop_search_space_dimension"] / 2
    assert reach < spacing / 2, "a scan would fit the neighbouring aisle just as well"
