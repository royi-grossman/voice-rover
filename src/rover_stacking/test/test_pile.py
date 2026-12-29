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


def lids(slots, spacing=0.014) -> np.ndarray:
    """What a depth camera sees from above: points on the lids that nothing covers."""
    points = []
    for x, y in np.mgrid[-0.5:0.5:spacing, -0.5:0.5:spacing].reshape(2, -1).T:
        over = [
            s.top for s in slots if abs(x - s.x) < s.size[0] / 2 and abs(y - s.y) < s.size[1] / 2
        ]
        points.append((x, y, max(over, default=0.0)))
    return np.array(points)


@pytest.mark.parametrize("boxes", [[SMALL] * 27, [SIZES[i % 3] for i in range(20)]])
def test_a_pile_that_stands_there_is_recognised(boxes):
    """After a restart the robot only knows what it sees."""
    slots = pile.plan(boxes, REACH)
    for count in range(len(slots)):
        full = pile.filled(slots, lids(slots[:count]) + (0.012, -0.01, 0.004))
        assert full == set(range(count))
        assert pile.next_free(slots, full, boxes[slots[count].box]) == count
    full = pile.filled(slots, lids(slots))
    assert pile.next_free(slots, full, SMALL) is None


def test_the_next_box_of_another_size_waits_for_what_it_stands_on():
    slots = pile.plan([SIZES[i % 3] for i in range(20)], REACH)
    assert pile.next_free(slots, set(), SMALL) is None
    assert pile.next_free(slots, set(), Box(0.5, 0.5, 0.5)) is None


def test_the_pile_lines_up_with_the_boxes_that_stand_there():
    slots = pile.plan([SMALL] * 27, REACH)
    thought = Frame(1.0, -2.0, 0.6)
    really = Frame(1.012, -2.01, 0.6 + math.radians(2))
    seen = [(*really.out(s.x, s.y), s.z, really.yaw + math.pi / 2) for s in slots[2:13]]
    frame, found = pile.fit(thought, slots, [*seen, (5.0, 0.0, 0.0, 0.0)], slots[13])
    assert found == set(range(2, 13))
    assert (
        math.dist(frame.out(slots[13].x, slots[13].y), really.out(slots[13].x, slots[13].y)) < 0.001
    )
    assert frame.yaw == pytest.approx(really.yaw, abs=math.radians(0.1))
    assert pile.fit(thought, slots, []) == (thought, set())


def test_frames():
    frame = Frame(1.0, 2.0, 0.7)
    assert frame.into(*frame.out(0.3, -0.2)) == pytest.approx((0.3, -0.2))
    slots = pile.plan([SMALL] * 27, REACH)
    corner = Frame(1.0, 2.0, math.pi / 2)
    middle = pile.from_corner(corner, slots)
    assert (middle.x, middle.y) == pytest.approx((1.0 - 0.143, 2.143))


def test_a_pile_is_no_wider_than_the_room():
    for boxes in ([SMALL] * 27, [pile.Box(0.15, 0.15, 0.1)] * 6 + [SMALL] * 14):
        low, high = pile.outline(pile.plan(boxes, Reach(0.62, wide=0.32)))
        assert high[1] - low[1] <= 0.32 + 1e-9
    with pytest.raises(pile.CannotBuild):
        pile.plan([SMALL] * 9, Reach(0.62, wide=0.05))


def test_only_what_the_camera_sees_through_is_empty():
    slots = pile.plan([SMALL] * 27, pile.Reach(0.6), middle_first=True)
    ground = np.array([(x, y, 0.0) for x in np.arange(-1, 2, 0.02) for y in np.arange(-1, 1, 0.02)])
    eye = (-0.8, 0.0, 1.1)
    assert pile.empty(slots, ground, eye) == set(range(len(slots)))
    behind = ground[ground[:, 0] < slots[0].x - 0.1]  # everything farther away is hidden
    seen = pile.empty(slots, behind, eye)
    assert 0 not in seen
    assert pile.next_free(slots, set(), SMALL, set()) is None
    assert pile.next_free(slots, set(), SMALL, {0}) == 0


def lid(x: float, y: float, top: float, side: float = 0.09) -> list[tuple[float, float, float]]:
    """What a depth camera sees of it."""
    steps = np.arange(-side / 2 + 0.007, side / 2, 0.015)
    return [(x + a, y + b, top) for a in steps for b in steps]


def test_nothing_is_put_on_slots_that_are_only_half_covered():
    """The pile was measured half a slot off. One box then filled two slots, the first layer seemed
    to be complete, and the eighth box was let go where there was nothing below it."""
    slots = pile.plan([SMALL] * 27, Reach(0.5), middle_first=True)
    floor = [i for i, s in enumerate(slots) if s.z == 0]
    boxes = [slots[i] for i in floor[:-2]]
    end, last = slots[floor[-2]], slots[floor[-1]]
    middle = (end.x + last.x) / 2, (end.y + last.y) / 2
    assert math.dist((end.x, end.y), (last.x, last.y)) < 0.1
    seen = np.array([p for s in boxes for p in lid(s.x, s.y, s.top)] + lid(*middle, end.top))
    full = pile.filled(slots, seen, margin=0.012)
    assert full == set(floor)  # both, by the one box between them
    stable = pile.firm(slots, full, seen)
    assert stable == set(floor[:-2])
    above = pile.next_free(slots, full, SMALL, stable=stable)
    below = [i for i in floor if pile._under(slots[i], slots[above])]
    assert below and not {floor[-2], floor[-1]} & set(below)


def test_what_carries_others_is_firm_though_its_lid_is_hidden():
    slots = pile.plan([SMALL] * 27, Reach(0.5), middle_first=True)
    top = max(range(27), key=lambda i: slots[i].z)
    below = {i for i in range(27) if pile._under(slots[i], slots[top])}
    seen = np.array(lid(slots[top].x, slots[top].y, slots[top].top))
    assert below and pile.firm(slots, below | {top}, seen) == below | {top}
