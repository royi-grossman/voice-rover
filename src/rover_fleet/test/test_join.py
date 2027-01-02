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

from rover_benchmark import map_error  # noqa: E402
from rover_benchmark.sim import load_layout  # noqa: E402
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


def walls(folder, layout):
    """Where the map has walls, in the hall's own frame. Robot 1 starts where its map begins."""
    grid = load_grid(folder)
    points = map_error.occupied_points(grid.cells.astype(np.int16), grid.resolution, grid.origin)
    return map_error.to_world(layout["start"], points)


def places_of(folder, layout):
    places = yaml.safe_load((folder / "places.yaml").read_text())
    return {
        name: map_error.to_world(layout["start"], np.array([at[:2]]))[0]
        for name, at in places.items()
    }


def true_position(place, drawn, layout):
    """Where a place really is: the walls around it, laid on those of the hall, take it along."""
    near = drawn[np.hypot(*(drawn - place).T) < 6.0]
    shift = np.zeros(2)
    for step, reach in ((0.05, 8), (0.01, 5)):
        offsets = step * np.mgrid[-reach : reach + 1, -reach : reach + 1].reshape(2, -1).T
        # The last part: along a bare wall nothing tells, and the place stays where it is.
        shift = min(
            shift + offsets,
            key=lambda by: (
                np.minimum(map_error.wall_errors(near + by, layout), 0.2).mean()
                + 0.001 * np.hypot(*by)
            ),
        )
    return place + shift


def test_it_is_still_the_same_hall(joined):
    one, both, _ = joined
    free = [np.count_nonzero(load_grid(folder).cells == 0) for folder in (one, both)]
    # What is lost are slivers in the corners, which only single rays from far away had reached.
    # This map was driven once, with few scans; on one made by two robots 0.2 % were lost.
    assert free[1] == pytest.approx(free[0], rel=0.05)


def test_joining_brings_the_map_no_further_from_the_true_hall(joined):
    """Not compared with the map before: that is turned by 0.45 degrees against the hall itself."""
    one, both, _ = joined
    layout = load_layout(HALL)
    before, after = (
        np.percentile(map_error.wall_errors(walls(folder, layout), layout), 95)
        for folder in (one, both)
    )
    assert after <= before + 0.01
    places, moved = places_of(one, layout), places_of(both, layout)
    assert places.keys() == moved.keys()
    for name, place in places.items():
        true = true_position(place, walls(one, layout), layout)
        off = [np.hypot(*(at - true)) for at in (place, moved[name])]
        assert off[1] <= off[0] + 0.05, name
