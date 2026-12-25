import math
from pathlib import Path

import numpy as np
import pytest

from rover_benchmark import geometry, map_error
from rover_benchmark.nav_check import GOALS
from rover_gazebo import layout as layout_lib

CONFIG = Path(__file__).resolve().parents[2] / "rover_gazebo"
LAYOUTS = {name: layout_lib.load(layout_lib.find(name, CONFIG)) for name in GOALS}
RESOLUTION = 0.05


def perfect_map(layout, shift=(0.0, 0.0)):
    """The map an ideal robot would draw, `shift` metres off in its own frame."""
    size = max(layout["size"]) * 2.2
    n = round(size / RESOLUTION)
    origin = (-size / 2, -size / 2)
    centres = (np.arange(n) + 0.5) * RESOLUTION - size / 2
    cells = np.stack(np.meshgrid(centres, centres), axis=-1).reshape(-1, 2) - shift
    world = map_error.to_world(layout["start"], cells)
    distance = np.min(
        [map_error.signed_distances(world, b) for b in map_error.lidar_boxes(layout)], axis=0
    )
    half = np.array(layout["size"]) / 2
    data = np.full(len(world), -1)
    data[np.all(np.abs(world) < half, axis=1) & (distance > 0)] = 0
    data[np.abs(distance) < RESOLUTION / 2] = 100
    return data.reshape(n, n), RESOLUTION, origin


def errors(layout, grid):
    points = map_error.to_world(layout["start"], map_error.occupied_points(*grid))
    return map_error.wall_errors(points, layout)


@pytest.mark.parametrize("name", GOALS)
def test_a_perfect_map_has_no_error(name):
    grid = perfect_map(LAYOUTS[name])
    assert errors(LAYOUTS[name], grid).max() <= RESOLUTION / 2
    assert map_error.mapped_share(*grid, LAYOUTS[name]) == 1.0


def test_a_shifted_map_is_found_out():
    layout = LAYOUTS["warehouse_large"]
    shifted = errors(layout, perfect_map(layout, (0.5, 0.5)))
    assert np.percentile(shifted, 95) > 0.4


def test_an_unfinished_map_is_found_out():
    layout = LAYOUTS["warehouse_large"]
    data, resolution, origin = perfect_map(layout)
    data[data.shape[0] // 2 :] = -1  # everything north of the start
    assert map_error.mapped_share(data, resolution, origin, layout) < 0.5


def test_to_world_inverts_to_map():
    start = {"x": 1.0, "y": -2.0, "yaw": 0.7}
    mapped = geometry.to_map(start, 3.0, 4.0)[:2]
    assert map_error.to_world(start, np.array([mapped]))[0] == pytest.approx([3.0, 4.0])


def test_distance_is_measured_to_the_surface_from_both_sides():
    box = layout_lib.Box("b", 0.0, 0.0, math.pi / 2, 2.0, 1.0, 1.0)
    points = np.array([[0.0, 1.5], [0.4, 0.0], [0.0, 0.0]])
    assert map_error.signed_distances(points, box) == pytest.approx([0.5, -0.1, -0.5])


@pytest.mark.parametrize("name", GOALS)
def test_goals_can_be_reached_and_the_first_leg_is_blocked_by_a_pallet(name):
    layout, goals = LAYOUTS[name], GOALS[name]
    floor = map_error.reachable_floor(layout)
    start = (layout["start"]["x"], layout["start"]["y"])
    for (x0, y0), (x, y, _) in zip([start, *(g[:2] for g in goals)], goals, strict=False):
        assert np.hypot(*(floor - (x, y)).T).min() < 0.1
        # Nav2 plans in a window of 25 m to every side of the robot.
        assert max(abs(x - x0), abs(y - y0)) < 25
    line = np.linspace(start, goals[0][:2], 100)
    pallets = [b for b in layout_lib.boxes(layout, "low_obstacles") if "pallet" in b.name]
    assert min(map_error.signed_distances(line, b).min() for b in pallets) < 0
