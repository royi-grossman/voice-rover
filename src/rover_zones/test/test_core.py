import json

import numpy as np
import pytest

from rover_zones import core


def add(zones, kind="keepout", a=(1, 1), b=(3, 2), robot=(0.0, 0.0)):
    return core.apply(zones, json.dumps({"op": "add", "kind": kind, "from": a, "to": b}), robot)


def test_corners_in_any_order():
    assert add([], a=(3, 2), b=(1, 1)) == [core.Zone("keepout", 1, 1, 3, 2)]


def test_clear():
    assert core.apply(add([]), '{"op": "clear"}', None) == []


@pytest.mark.parametrize(
    "text",
    [
        "nonsense",
        "[]",
        '{"op": "add"}',
        '{"op": "add", "kind": "x", "from": [0, 0], "to": [1, 1]}',
        '{"op": "add", "kind": "slow", "from": [0, 0], "to": [NaN, 1]}',
        '{"op": "add", "kind": "slow", "from": [0, 0], "to": [0.05, 1]}',
    ],
)
def test_refuses_rubbish(text):
    with pytest.raises(core.Refused):
        core.apply([], text, (0.0, 0.0))


def test_no_keepout_around_the_robot_or_right_beside_it():
    with pytest.raises(core.Refused):
        add([], robot=(2.0, 1.5))
    with pytest.raises(core.Refused):
        add([], robot=(0.7, 1.5))
    assert add([], kind="slow", robot=(2.0, 1.5))


def test_keepout_mask_has_a_margin():
    grid, left, bottom = core.keepout_mask(add(add([]), kind="slow", a=(5, 5), b=(6, 6)))
    assert (left, bottom) == pytest.approx((0.7, 0.7))
    assert grid.shape == pytest.approx((32, 52), abs=1)
    assert np.all(grid[1:-1, 1:-1] == 100)


def test_speed_mask_limits_only_inside_and_covers_everything():
    grid, left, bottom = core.speed_mask(add([], kind="slow", a=(5, 5), b=(6, 6)), 40)
    assert (left, bottom) == (-40.0, -40.0) and grid.shape == (800, 800)
    assert grid[455, 455] == 40 and grid[455, 470] == 0


def test_cleared_zones_lift_the_limit_everywhere():
    grid, _, _ = core.speed_mask([], 40)
    assert grid.shape == (800, 800) and not grid.any()
    assert not core.keepout_mask([])[0].any()
