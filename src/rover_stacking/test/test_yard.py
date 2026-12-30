"""Many piles, for a builder that only has to get in front of them."""

import math
from itertools import pairwise

import numpy as np
import pytest

from rover_stacking import pile, yard
from rover_stacking.pile import Box

SMALL = Box(0.09, 0.09, 0.12, 0.35)
SIZES = [Box(0.15, 0.15, 0.10, 0.9), Box(0.12, 0.12, 0.10, 0.6), SMALL]


def anywhere(stack, own, standing, floor) -> bool:
    return True


def wall(a, b) -> np.ndarray:
    return np.linspace(a, b, math.ceil(math.dist(a, b) / 0.04) + 1)


BEHIND = wall((0.55, -4), (0.55, 4))


def floor(*walls, **kwargs) -> yard.Floor:
    return yard.Floor(np.concatenate([BEHIND, *walls]), **kwargs)


def overlaps(slots) -> int:
    low, high = pile.edges(slots)
    apart = np.maximum(low[:, None] - high[None], low[None] - high[:, None]).max(axis=2)
    return int(np.count_nonzero(np.triu(apart < -1e-6, 1)))


@pytest.mark.parametrize("count", [324, 1000])
def test_equal_boxes_look_like_one_block(count):
    planned = yard.plan([SMALL] * count, 0.5, floor(), anywhere)
    slots = planned.slots
    assert sorted(s.box for s in slots) == list(range(count)) and not planned.missing
    assert not overlaps(slots)
    for axis in ("x", "y"):
        lines = sorted({round(getattr(s, axis), 6) for s in slots})
        assert all(b - a == pytest.approx(0.098) for a, b in pairwise(lines))
    low, high = pile.outline(slots)
    assert high[2] == pytest.approx(0.48) and high[0] - low[0] == pytest.approx(0.874)
    if count == 324:
        assert np.abs([low[:2], high[:2]]).max() == pytest.approx(0.437)  # in the painted square


def test_the_first_box_is_in_the_middle_then_the_far_side_comes_first():
    planned = yard.plan([SMALL] * 324, 0.5, floor(), anywhere)
    first, *rest = planned.slots
    assert (first.x, first.y, first.z) == pytest.approx((0, 0, 0))
    assert [p.row for p in planned.piles] == [2] * 3 + [1] * 3 + [0] * 3
    # One pile is full before the next one is begun.
    assert len({s.x for s in rest[:36]}) == 3 and max(s.top for s in rest[:36]) > 0.47


@pytest.mark.parametrize("count", [1, 5, 36, 37, 200])
def test_every_box_stands_on_something_when_its_turn_comes(count):
    slots = yard.plan([SMALL] * count, 0.5, floor(), anywhere).slots
    assert len(slots) == count
    assert all(pile.support(s, slots[:i]) >= pile.SUPPORT for i, s in enumerate(slots))


def test_one_size_for_each_pile():
    planned = yard.plan(SIZES * 100, 0.5, floor(), anywhere)
    assert not planned.missing and not overlaps(planned.slots)
    assert all(len({s.box for s in p.stacks}) == 1 for p in planned.piles)
    assert {p.stacks[0].box for p in planned.piles[:3]} == set(SIZES)  # side by side


def test_beside_a_wall_it_goes_on_to_the_other_side():
    planned = yard.plan([SMALL] * 700, 0.5, floor(wall((0.55, 0.7), (-3, 0.7))), anywhere)
    assert not planned.missing
    assert {p.column for p in planned.piles} == {0, 1, 2, -1, -2, -3, -4}


def test_a_way_through_stays_free():
    """With a wall 1.35 m from the middle of the square, a third row would leave less than Nav2
    needs."""
    planned = yard.plan([SMALL] * 324, 0.5, floor(wall((-1.35, -4), (-1.35, 4))), anywhere)
    assert {p.row for p in planned.piles} == {2, 1} and planned.missing == 108
    place = (-0.7, 1.4)
    kept = yard.plan([SMALL] * 1000, 0.5, floor(keep=[place]), anywhere)
    assert all(
        math.hypot(max(abs(s.x - place[0]) - 0.045, 0), max(abs(s.y - place[1]) - 0.045, 0)) > 0.45
        for s in kept.slots
    )


def test_what_the_builder_does_not_reach_is_left_out_without_holes():
    def not_there(stack, own, standing, floor) -> bool:
        return math.dist((stack.x, stack.y), (0.294, 0.294)) > 0.01

    planned = yard.plan([SMALL] * 324, 0.5, floor(), not_there)
    out = {(round(s.x, 3), round(s.y, 3)) for s in planned.left_out}
    assert out == {(0.294, 0.294), (0.392, 0.294), (0.294, 0.392), (0.392, 0.392)}
    slots = planned.slots
    assert len(slots) == 324 and any(s.y > 0.44 or s.y < -0.44 for s in slots)  # goes on beside
    assert not overlaps(slots)
