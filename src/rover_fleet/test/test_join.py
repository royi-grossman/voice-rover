"""The map two robots have made together, as join_graphs writes it."""

import re
import subprocess
import tarfile
from pathlib import Path

import numpy as np
import pytest
import yaml

pytest.importorskip("rclpy")
from ament_index_python.packages import get_package_prefix  # noqa: E402

from rover_maps.core import load_grid  # noqa: E402

HALL = "warehouse_large"
# slam_toolbox draws the map anew from all scans every second. With 2.9 scans for each square metre
# of this hall the robots lost their position on a slow computer, with 0.8 they did not.
SCANS_PER_M2 = 1.0


@pytest.fixture(scope="module")
def joined(tmp_path_factory):
    """Two robots that have both driven the whole hall: the same map twice."""
    folder = tmp_path_factory.mktemp("maps")
    with tarfile.open(Path(__file__).parents[1] / f"maps/{HALL}.tar.xz") as archive:
        archive.extractall(folder, filter="data")
    one = folder / HALL
    places = yaml.safe_load((one / "places.yaml").read_text())
    robot = {"graph": str(one / "graph"), "shift": [0.0, 0.0, 0.0], "places": places}
    both = folder / "both"
    both.mkdir()
    (both / "join.yaml").write_text(yaml.safe_dump({"robots": [robot, robot]}))
    tool = Path(get_package_prefix("rover_fleet_map")) / "lib/rover_fleet_map/join_graphs"
    told = subprocess.run(
        [str(tool), str(both)], capture_output=True, text=True, timeout=300, check=True
    ).stdout
    return one, both, told


def test_a_floor_driven_twice_does_not_make_the_map_heavy(joined):
    one, both, told = joined
    scans, kept = map(int, re.search(r"joined (\d+) scans, kept (\d+)", told).groups())
    floor = np.count_nonzero(load_grid(both).cells == 0) * load_grid(both).resolution ** 2
    assert scans > 1.5 * floor, "enough of them that thinning matters here"
    assert kept < SCANS_PER_M2 * floor
    assert (both / "graph.posegraph").stat().st_size < (one / "graph.posegraph").stat().st_size


def test_it_is_still_the_same_hall(joined):
    one, both, _ = joined
    free = [np.count_nonzero(load_grid(folder).cells == 0) for folder in (one, both)]
    # What is lost are slivers in the corners, which only single rays from far away had reached.
    # This map was driven once, with few scans; on one made by two robots 0.2 % were lost.
    assert free[1] == pytest.approx(free[0], rel=0.05)
    places = [yaml.safe_load((folder / "places.yaml").read_text()) for folder in (one, both)]
    assert places[0].keys() == places[1].keys()
    for name, at in places[0].items():
        assert places[1][name][:2] == pytest.approx(at[:2], abs=0.1), name
