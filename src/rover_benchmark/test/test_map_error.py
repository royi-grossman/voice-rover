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
    (width, depth), start = layout["size"], layout["start"]
    assert start["yaw"] == 0.0  # so the grid is parallel to the walls
    x = np.arange(-width / 2 - 0.5, width / 2 + 0.5, RESOLUTION) + RESOLUTION / 2
    y = np.arange(-depth / 2 - 0.5, depth / 2 + 0.5, RESOLUTION) + RESOLUTION / 2
    world = np.stack(np.meshgrid(x, y), axis=-1).reshape(-1, 2)
    distance = np.min(
        [map_error.signed_distances(world, b) for b in map_error.lidar_boxes(layout)], axis=0
    )
    data = np.full(len(world), -1)
    data[np.all(np.abs(world) < (width / 2, depth / 2), axis=1) & (distance > 0)] = 0
    data[np.abs(distance) < RESOLUTION / 2] = 100
    corner = world[0] - RESOLUTION / 2
    origin = (corner[0] - start["x"] + shift[0], corner[1] - start["y"] + shift[1])
    return data.reshape(len(y), len(x)), RESOLUTION, origin


def errors(layout, grid):
    points = map_error.to_world(layout["start"], map_error.occupied_points(*grid))
    return map_error.wall_errors(points, layout)


@pytest.mark.parametrize("name", GOALS)
def test_a_perfect_map_has_no_error(name):
    grid = perfect_map(LAYOUTS[name])
    assert errors(LAYOUTS[name], grid).max() < RESOLUTION * 0.51
    assert map_error.mapped_share(*grid, LAYOUTS[name]) == 1.0


def test_a_shifted_map_is_found_out():
    layout = LAYOUTS["warehouse_large"]
    shifted = errors(layout, perfect_map(layout, (0.5, 0.5)))
    assert np.percentile(shifted, 95) > 0.4


def test_an_unfinished_map_is_found_out():
    layout = LAYOUTS["warehouse_large"]
    data, resolution, origin = perfect_map(layout)
    data[data.shape[0] // 2 :] = -1  # the northern half
    assert map_error.mapped_share(data, resolution, origin, layout) < 0.6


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


def test_a_wall_drawn_twice_is_seen_and_a_person_is_not():
    along = np.arange(0.0, 3.0, 0.05)
    wall = np.stack([along, np.zeros_like(along)], axis=1)
    twice = wall + (0.0, 0.3)
    person = np.array([[1.0, 1.5], [1.05, 1.5], [1.1, 1.55]])
    points = np.concatenate([wall, person])
    errors = np.abs(points[:, 1])
    assert map_error.longest_double(points, errors) < 0.3
    points = np.concatenate([wall, person, twice])
    errors = np.abs(points[:, 1])
    assert map_error.longest_double(points, errors) == pytest.approx(2.95, abs=0.1)
    assert map_error.longest_double(wall, np.zeros(len(wall))) == 0.0
    bent = wall + (0.0, 0.3)
    assert map_error.longest_double(bent, bent[:, 1]) == 0.0
