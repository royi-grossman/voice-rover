import numpy as np
import pytest

from rover_confidence import core


def room():
    cells = np.zeros((100, 120), np.int8)  # 6 x 5 m
    cells[0, :] = cells[-1, :] = cells[:, 0] = cells[:, -1] = 100
    return cells


def walls(shift=0.0):
    x, y = np.arange(0.1, 5.9, 0.05), np.arange(0.1, 4.9, 0.05)
    points = np.vstack(
        [
            np.column_stack([x, np.full_like(x, 0.02)]),
            np.column_stack([x, np.full_like(x, 4.98)]),
            np.column_stack([np.full_like(y, 0.02), y]),
            np.column_stack([np.full_like(y, 5.98), y]),
        ]
    )
    return points + shift


def fit(cells, points):
    return core.fit(cells, core.obstacles(cells), (0.0, 0.0), 0.05, points)


def test_the_fit_falls_as_the_pose_gets_worse():
    cells = room()
    assert fit(cells, walls()) > 0.98
    assert fit(cells, walls(0.3)) < 0.2


def test_unmapped_ground_says_nothing():
    cells = room()
    beyond = walls() + (20.0, 0.0)
    assert fit(cells, beyond) is None
    assert fit(cells, np.vstack([walls(), beyond])) > 0.98


def test_it_takes_several_looks_to_change_its_mind():
    doubt = core.Doubt()
    assert not doubt.look(0.5) and not doubt.look(0.5)
    assert not doubt.look(0.95)  # one good look starts the count again
    assert [doubt.look(v) for v in (0.5, None, 0.6, 0.7)] == [False, False, False, True]
    assert doubt.unsure
    assert [doubt.look(v) for v in (0.85, 0.95, 0.95, 0.95)] == [False, False, False, True]
    assert not doubt.unsure


@pytest.mark.parametrize("value", [core.UNSURE, core.SURE])
def test_the_borders(value):
    assert core.UNSURE < core.SURE
    assert 0.0 < value < 1.0
