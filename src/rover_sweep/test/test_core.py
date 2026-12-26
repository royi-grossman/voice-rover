import math

import numpy as np
import pytest

from rover_sweep import core


def hall():
    """8 x 8 m of free floor with walls, and a post in the middle."""
    cells = np.zeros((160, 160), np.int8)
    cells[0, :] = cells[-1, :] = cells[:, 0] = cells[:, -1] = 100
    cells[70:90, 50:60] = 100  # x 2.5 to 3.0, y 3.5 to 4.5
    return core.Grid(cells, 0.05, (0.0, 0.0))


def test_the_area_lies_before_the_sign():
    area = core.area_of(5.0, 4.0, 0.0)  # facing east
    assert area.centre == (5.0 - (core.DEPTH / 2 - core.AHEAD), 4.0)
    assert area.contains(np.array(5.2), np.array(5.9))
    assert not area.contains(np.array(5.5), np.array(4.0))


def test_lanes_go_back_and_forth_and_around_what_stands_there():
    grid = hall()
    area = core.Area((3.0, 4.0), 0.0)
    pieces = core.lanes(grid, area)
    assert len(pieces) > 7  # lanes cut in two by the post
    directions = {math.copysign(1, b[1] - a[1]) for a, b in pieces}
    assert directions == {1.0, -1.0}
    allowed = core.room(grid)
    for a, b in pieces:
        for x, y in (a, b):
            assert allowed[int(y / 0.05), int(x / 0.05)]


def test_driving_the_lanes_covers_most_of_the_floor():
    grid = hall()
    area = core.Area((5.0, 4.0), 0.0)
    path = [p for piece in core.lanes(grid, area) for p in piece]
    assert core.share(grid, area, path) > 0.9
    assert core.share(grid, area, path[:2]) < 0.3
    assert core.share(grid, area, []) == 0.0


def test_unmapped_floor_is_neither_counted_nor_driven():
    grid = hall()
    grid.cells[:, 100:] = -1
    area = core.Area((5.0, 4.0), 0.0)
    assert core.floor(grid, area)[:, 100:].sum() == 0
    assert all(x < 5.0 for piece in core.lanes(grid, area) for x, _ in piece)


def test_what_can_be_reached_leaves_out_only_the_corners_and_edges():
    grid = hall()
    reachable = core.swept_from(grid, core.room(grid))
    free = grid.cells == 0
    assert 0.9 < (reachable & free).sum() / free.sum() < 1.0


def test_lanes_are_squared_to_the_walls_in_the_map():
    walls = core.wall_direction(hall())
    assert abs(walls) < 0.02
    assert core.squared(2.1, walls) == pytest.approx(math.pi / 2 + walls)
    assert core.squared(2.1, None) == 2.1
