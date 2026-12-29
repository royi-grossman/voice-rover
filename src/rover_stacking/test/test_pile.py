"""Piles of up to 300 boxes: nothing overlaps, everything is held, straight and within reach."""

import math
import random

import numpy as np
import pytest

from rover_stacking import pile
from rover_stacking.pile import Box, Frame, Reach

SMALL = Box(0.09, 0.09, 0.12, 0.35)
SIZES = [Box(0.18, 0.12, 0.10, 0.9), Box(0.12, 0.12, 0.10, 0.6), SMALL]


def far(top: float) -> float:
    """An arm of 0.74 m on a robot whose front has to stay 0.26 m from the pile."""
    height = top + 0.135 + 0.115 - 0.42
    return math.sqrt(max(0.739**2 - height**2, 0.0)) - 0.26


REACH = Reach(0.62, far)


def mixture(count: int, seed: int = 1) -> list[Box]:
    return random.Random(seed).choices(SIZES, k=count)


def check(slots, boxes, reach=REACH, gap=pile.GAP):
    assert sorted(s.box for s in slots) == list(range(len(boxes)))
    assert all(sorted(s.size[:2]) == sorted(boxes[s.box].size[:2]) for s in slots)
    low, high = pile.edges(slots)
    for i in range(len(slots)):
        level = (low[:i, 2] < high[i, 2] - 1e-6) & (high[:i, 2] > low[i, 2] + 1e-6)
        apart = np.maximum(low[:i, :2] - high[i, :2], low[i, :2] - high[:i, :2]).max(axis=1)
        assert (apart[level] > gap - 1e-3).all(), "two boxes overlap"
        # What it stands on is there, nothing is above it, and it can be reached.
        assert pile.support(slots[i], slots[:i]) >= pile.SUPPORT
        assert not ((apart < -1e-5) & (low[:i, 2] > high[i, 2] - 1e-6)).any()
        near, top = low[: i + 1, 0].min(), high[: i + 1, 2].max()
        assert slots[i].x - near <= reach.far(top) + 1e-6 and high[i, 2] <= reach.high + 1e-6


def test_27_equal_boxes_become_three_layers_of_nine():
    slots = pile.plan([SMALL] * 27, REACH)
    check(slots, [SMALL] * 27)
    assert [round(s.z, 3) for s in slots] == [0.0] * 9 + [0.12] * 9 + [0.24] * 9
    rows = [s.x for s in slots[:9]]
    assert rows == sorted(rows, reverse=True) and len(set(np.round(rows, 6))) == 3
    low, high = pile.outline(slots)
    assert high - low == pytest.approx((0.286, 0.286, 0.36))
    assert (low + high)[:2] == pytest.approx((0, 0))  # centred on its frame


def test_300_equal_boxes_have_straight_sides():
    slots = pile.plan([SMALL] * 300, REACH)
    check(slots, [SMALL] * 300)
    low, high = pile.outline(slots)
    assert max(high - low) / min(high - low) < 1.4
    lows, _ = pile.edges(slots)
    for axis in (0, 1):  # columns above each other, all of them in line
        lines = np.unique(np.round(lows[:, axis], 4))
        assert np.diff(lines) == pytest.approx(SMALL.length + pile.GAP, abs=1e-3)


@pytest.mark.parametrize("seed", [1, 2])
def test_300_boxes_of_three_sizes(seed):
    boxes = mixture(300, seed)
    slots = pile.plan(boxes, REACH)
    check(slots, boxes)
    low, high = pile.outline(slots)
    # A cube of them would be 0.8 m high, further than the arm reaches: a flatter pile, well filled.
    assert max(high - low) / min(high - low) < 2.2
    assert sum(math.prod(b.size) for b in boxes) / math.prod(high - low) > 0.7
    # Large and heavy at the bottom.
    ground = [boxes[s.box] for s in slots if s.z < pile.LEVEL]
    assert np.mean([b.weight for b in ground]) > np.mean([b.weight for b in boxes])
    # The faces towards the far side and to the right are flat: they all begin at one plane.
    lows, highs = pile.edges(slots)
    assert np.isclose(highs[:, 0], high[0], atol=0.002).sum() > 10
    assert np.isclose(lows[:, 1], low[1], atol=0.002).sum() > 10


def test_20_boxes_of_three_sizes():
    boxes = [SIZES[i % 3] for i in range(20)]
    slots = pile.plan(boxes, REACH)
    check(slots, boxes)
    low, high = pile.outline(slots)
    assert max(high - low) < 0.6


def test_with_a_short_arm_the_far_part_grows_first():
    short = Reach(0.40, lambda top: 0.16)
    slots = pile.plan([SMALL] * 27, short)
    check(slots, [SMALL] * 27, short)
    assert [round(s.z, 2) for s in slots[:9]] != [0.0] * 9
    with pytest.raises(pile.CannotBuild):
        pile.plan([SMALL] * 27, Reach(0.40, lambda top: 0.01))
    with pytest.raises(pile.CannotBuild):
        pile.plan([SMALL], Reach(0.10))


def test_a_pile_that_may_stay_at_one_box_begins_in_the_middle():
    slots = pile.plan([SMALL] * 27, REACH, middle_first=True)
    assert (slots[0].x, slots[0].y, slots[0].z) == pytest.approx((0, 0, 0))
    check(slots, [SMALL] * 27)


def test_a_pile_that_stands_there_is_recognised():
    slots = pile.plan([SMALL] * 27, REACH)
    assert pile.next_free(pile.occupied(slots, [])) == 0
    # Eleven boxes. The camera does not see all of them, and none quite where it is.
    seen = [(s.x + 0.012, s.y - 0.01, s.z + 0.005) for s in slots[3:11]]
    assert pile.next_free(pile.occupied(slots, seen)) == 11
    everything = [(s.x, s.y, s.z) for s in slots]
    assert pile.next_free(pile.occupied(slots, everything)) is None
    far_away = [(1.0, 1.0, 0.0)]
    assert pile.next_free(pile.occupied(slots, far_away)) == 0


def test_a_box_lines_up_with_those_beside_it():
    slots = pile.plan([SMALL] * 27, REACH)
    assert pile.beside(slots[4], slots, [None] * 27) == (slots[4].x, slots[4].y, 0.0)
    # The whole pile stands 2 cm further and turned by 3 degrees.
    moved = Frame(0.02, 0.01, math.radians(3))
    seen = [(*moved.out(s.x, s.y), moved.yaw) if i < 13 else None for i, s in enumerate(slots)]
    there = pile.beside(slots[13], slots, seen)
    assert there == pytest.approx((*moved.out(slots[13].x, slots[13].y), moved.yaw), abs=1e-6)


def test_frames():
    frame = Frame(1.0, 2.0, 0.7)
    assert frame.into(*frame.out(0.3, -0.2)) == pytest.approx((0.3, -0.2))
    slots = pile.plan([SMALL] * 27, REACH)
    corner = Frame(1.0, 2.0, math.pi / 2)
    middle = pile.from_corner(corner, slots)
    assert (middle.x, middle.y) == pytest.approx((1.0 - 0.143, 2.143))
