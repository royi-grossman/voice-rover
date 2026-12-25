import math

import numpy as np
import pytest

from rover_maps import core

RES = 0.05


def room(extra=()):
    """12 x 8 m with a pillar and a shelf, so that it looks different from every spot."""
    cells = np.zeros((160, 240), np.int8)
    cells[0:2, :] = cells[-2:, :] = cells[:, 0:2] = cells[:, -2:] = 100
    cells[40:60, 60:70] = 100  # a pillar
    cells[110:114, 130:200] = 100  # a shelf
    for row, column in extra:
        cells[row : row + 10, column : column + 10] = 100
    return core.Grid(cells, RES, (-3.0, -2.0))


def scan(grid, x, y, yaw, rays=360):
    """What a lidar there would see, by stepping along each ray."""
    angles = np.arange(rays) * math.tau / rays
    steps = np.arange(0.1, 14.0, 0.02)
    wx = x + np.cos(angles + yaw)[:, None] * steps
    wy = y + np.sin(angles + yaw)[:, None] * steps
    column = ((wx - grid.origin[0]) / grid.resolution).astype(int).clip(0, grid.cells.shape[1] - 1)
    row = ((wy - grid.origin[1]) / grid.resolution).astype(int).clip(0, grid.cells.shape[0] - 1)
    hit = grid.cells[row, column] >= 50
    ranges = steps[hit.argmax(axis=1)]
    return np.column_stack([ranges * np.cos(angles), ranges * np.sin(angles)])


@pytest.mark.parametrize("pose", [(0.0, 0.0, 0.0), (4.2, 1.1, 2.4), (-1.3, 3.9, -1.9)])
def test_the_robot_is_found_without_a_first_guess(pose):
    grid = room()
    match = core.locate(grid, scan(grid, *pose))
    assert math.dist((match.x, match.y), pose[:2]) < 0.07
    assert abs(math.remainder(match.yaw - pose[2], math.tau)) < math.radians(1.5)
    assert match.sure


def test_a_room_that_looks_the_same_from_two_spots_is_not_guessed():
    cells = np.zeros((100, 200), np.int8)
    cells[0:2, :] = cells[-2:, :] = cells[:, 0:2] = cells[:, -2:] = 100
    grid = core.Grid(cells, RES, (0.0, 0.0))
    assert not core.locate(grid, scan(grid, 2.0, 1.5, 0.3)).sure


def test_a_rough_position_is_made_exact():
    grid = room()
    match = core.locate(grid, scan(grid, 4.2, 1.1, 2.4), near=(3.6, 1.6, 2.1))
    assert math.dist((match.x, match.y), (4.2, 1.1)) < 0.07


def test_map_files_round_trip(tmp_path):
    grid = room()
    grid.cells[10:20, 10:20] = -1
    core.save_grid(grid, tmp_path)
    again = core.load_grid(tmp_path)
    assert (again.cells == grid.cells).all()
    assert (again.resolution, again.origin) == (RES, (-3.0, -2.0))


def test_compare_marks_what_was_added_and_removed():
    old, new = room(extra=[(30, 150)]), room(extra=[(80, 30)])
    picture, added, gone = core.compare(old, new)
    assert added == 100 and gone == 100
    assert picture.shape == (160, 240, 3)
    assert core.compare(old, old)[1:] == (0, 0)
