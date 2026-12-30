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


def new(kinds=(SMALL,), builder=anywhere) -> yard.Yard:
    return yard.Yard(kinds, 0.5, builder)


def places(slots) -> list[tuple]:
    return [(round(s.x, 6), round(s.y, 6), round(s.z, 6), s.size) for s in slots]


def restarted(old: yard.Yard, slots, floor) -> tuple[yard.Yard, list[int]]:
    """A yard that knows only which boxes stand there, and the numbers of their slots in it."""
    again = yard.Yard(old.kinds, 0.5, old.builder)
    standing = {}
    for one in old.piles:
        tops = {(s.x, s.y): 0 for s in one.stacks}
        for s in slots:
            if (s.x, s.y) in tops and s.size == one.box.size:
                tops[s.x, s.y] += 1
        taken = [yard.Stack(x, y, one.box, n) for (x, y), n in tops.items() if n]
        if taken:
            standing[one.cell] = one.box, taken
    again.restore(standing, floor)
    there = set(places(slots))
    return again, [i for i, p in enumerate(places(again.slots)) if p in there]


def overlaps(slots) -> int:
    low, high = pile.edges(slots)
    apart = np.maximum(low[:, None] - high[None], low[None] - high[:, None]).max(axis=2)
    return int(np.count_nonzero(np.triu(apart < -1e-6, 1)))


@pytest.mark.parametrize("count", [324, 1000])
def test_equal_boxes_look_like_one_block(count):
    planned = yard.plan([SMALL] * count, new(), floor())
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
    planned = yard.plan([SMALL] * 324, new(), floor())
    first, *rest = planned.slots
    assert (first.x, first.y, first.z) == pytest.approx((0, 0, 0))
    assert [p.row for p in planned.piles[1:]] == [2] * 3 + [1] * 2 + [0] * 3
    assert planned.piles[0].cell == (1, 1)  # it has waited with the first box
    # One pile is full before the next one is begun.
    assert len({s.x for s in rest[:36]}) == 3 and max(s.top for s in rest[:36]) > 0.47


@pytest.mark.parametrize("count", [1, 5, 36, 37, 200])
def test_every_box_stands_on_something_when_its_turn_comes(count):
    slots = yard.plan([SMALL] * count, new(), floor()).slots
    assert len(slots) == count
    assert all(pile.support(s, slots[:i]) >= pile.SUPPORT for i, s in enumerate(slots))


def test_one_size_for_each_pile():
    planned = yard.plan(SIZES * 100, new(SIZES), floor())
    assert not planned.missing and not overlaps(planned.slots)
    assert all(len({s.box for s in p.stacks}) == 1 for p in planned.piles)
    assert {p.stacks[0].box for p in planned.piles[:3]} == set(SIZES)  # side by side


def test_beside_a_wall_it_goes_on_to_the_other_side():
    planned = yard.plan([SMALL] * 700, new(), floor(wall((0.55, 0.7), (-3, 0.7))))
    assert not planned.missing
    assert {p.column for p in planned.piles} == {0, 1, 2, -1, -2, -3, -4}


def test_a_way_through_stays_free():
    """With a wall 1.35 m from the middle of the square, a third row would leave less than Nav2
    needs."""
    planned = yard.plan([SMALL] * 324, new(), floor(wall((-1.35, -4), (-1.35, 4))))
    assert {p.row for p in planned.piles} == {2, 1} and planned.missing == 108
    place = (-0.7, 1.4)
    kept = yard.plan([SMALL] * 1000, new(), floor(keep=[place]))
    assert all(
        math.hypot(max(abs(s.x - place[0]) - 0.045, 0), max(abs(s.y - place[1]) - 0.045, 0)) > 0.45
        for s in kept.slots
    )


def test_what_the_builder_does_not_reach_is_left_out_without_holes():
    def not_there(stack, own, standing, floor) -> bool:
        return math.dist((stack.x, stack.y), (0.294, 0.294)) > 0.01

    planned = yard.plan([SMALL] * 324, new(builder=not_there), floor())
    out = {(round(s.x, 3), round(s.y, 3)) for s in planned.left_out}
    assert out == {(0.294, 0.294), (0.392, 0.294), (0.294, 0.392), (0.392, 0.392)}
    slots = planned.slots
    assert len(slots) == 324 and any(s.y > 0.44 or s.y < -0.44 for s in slots)  # goes on beside
    assert not overlaps(slots)


# -- the grid never moves --------------------------------------------------------------------------


def test_it_makes_no_difference_how_many_boxes_are_asked_for():
    whole = places(yard.plan([SMALL] * 500, new(), floor()).slots)
    for count in (1, 2, 36, 37, 38, 150, 324, 325):
        assert places(yard.plan([SMALL] * count, new(), floor()).slots) == whole[:count]
    kept, taken = new(), []
    for i in range(150):  # one order after the other
        (slot,) = yard.plan([SMALL], kept, floor(), taken).slots
        taken.append(places(kept.slots).index(places([slot])[0]))
        assert places([slot])[0] == whole[i]


@pytest.mark.parametrize("count", [1, 2, 20, 37, 60, 110, 145, 290, 324, 380])
def test_after_a_restart_it_goes_on_where_it_was(count):
    whole = yard.plan([SMALL] * 450, new(), floor())
    again, taken = restarted(whole.yard, whole.slots[:count], floor())
    rest = yard.plan([SMALL] * (450 - count), again, floor(), taken)
    assert places(rest.slots) == places(whole.slots[count:])


def test_a_place_that_was_left_out_stays_so_after_a_restart():
    def without_a_corner(stack, own, standing, floor) -> bool:
        return stack.x < 0.3 or stack.y < 0.3

    whole = yard.plan([SMALL] * 200, new(builder=without_a_corner), floor())
    assert whole.left_out
    behind = [i for i, s in enumerate(whole.slots) if s.x > 0.2 and s.y > 0.2 and s.z > 0]
    again, _ = restarted(whole.yard, whole.slots[: behind[0] + 1], floor())
    again.builder = anywhere  # the map says something else now
    assert again.at((2, 2)).left_out == whole.left_out


def test_a_size_that_comes_late_moves_nothing():
    """The grid follows from the sizes the robot knows, and it can only take those."""
    kept = new(SIZES)
    first = places(yard.plan([SMALL] * 60, kept, floor()).slots)
    taken = [i for i, p in enumerate(places(kept.slots)) if p in first]
    late = yard.plan(SIZES * 20, kept, floor(), taken)
    assert not late.missing and not set(first) & set(places(late.slots))
    together = [s for i, s in enumerate(kept.slots) if i in taken] + late.slots
    assert len(together) == 120 and not overlaps(together)


@pytest.mark.parametrize("seed", range(5))
def test_a_map_that_changes_a_little_moves_nothing(seed):
    random = np.random.default_rng(seed)
    walls = [BEHIND + (0.03, 0), wall((0.58, 1.2), (-3, 1.2)), wall((-2.0, -4), (-2.0, 4))]

    def seen():
        things = np.concatenate(walls)
        return yard.Floor(things + random.uniform(-0.03, 0.03, things.shape))

    whole = yard.plan([SMALL] * 450, new(), seen())
    kept, taken = new(), []
    for i in range(0, 450, 15):  # another map every 15 boxes, and switched off every 45
        if i and i % 45 == 0:
            kept, taken = restarted(kept, whole.slots[:i], seen())
        some = yard.plan([SMALL] * 15, kept, seen(), taken)
        assert places(some.slots) == places(whole.slots[i : i + 15])
        there = set(places(whole.slots[: i + 15]))
        taken = [n for n, p in enumerate(places(kept.slots)) if p in there]


def test_a_pile_never_closes_the_way_to_one_that_is_not_finished():
    """Only from the front: whatever stands before a pile, in the same column, is in the way."""

    def from_the_front(stack, own, standing, floor) -> bool:
        return not any(s.x < stack.x - 0.2 and abs(s.y - stack.y) < 0.2 and s.top > 0.2
                       for s in standing)  # fmt: skip

    planned = yard.plan(SIZES * 100, new(SIZES, from_the_front), floor())
    assert not overlaps(planned.slots)
    for i, slot in enumerate(planned.slots):
        high = [s for s in planned.slots[:i] if s.top > 0.2]
        assert not any(s.x < slot.x - 0.3 and abs(s.y - slot.y) < 0.15 for s in high)


@pytest.mark.parametrize("begun, lost", [(5, 6), (10, 3), (12, 0)])
def test_a_stack_that_nobody_reaches_any_more_does_not_close_the_area(begun, lost):
    """Somebody else began the pile, or the map has moved. `lost`: the stack, by its first box: one
    without a box, one with a box in the first layer, and one with two."""
    kept = new()
    whole = places(yard.plan([SMALL] * 60, kept, floor()).slots)
    kept, taken = restarted(kept, yard.plan([SMALL] * (1 + begun), new(), floor()).slots, floor())
    x, y = whole[1 + lost][:2]
    kept.builder = lambda stack, *_: math.dist((stack.x, stack.y), (x, y)) > 0.01
    rest = yard.plan([SMALL] * 60, kept, floor(), taken)
    assert not rest.missing
    assert not any(math.dist((s.x, s.y), (x, y)) < 0.01 for s in rest.slots)
    assert len({p.cell for p in kept.piles}) >= 3 and not overlaps(rest.slots)
    # Left out for good once the pile is higher there, as it would be after a restart.
    left_out = [(round(s.x, 6), round(s.y, 6)) for p in kept.piles for s in p.left_out]
    assert left_out == ([(x, y)] if begun <= lost else [])


@pytest.mark.parametrize("begun", [5, 12])
def test_a_lost_stack_does_not_refuse_a_box_of_another_size(begun):
    first = new(SIZES)
    stood = yard.plan([SMALL] * (1 + begun), first, floor()).slots
    taken = [i for i, p in enumerate(places(first.slots)) if p in places(stood)]
    lost = stood[-1] if begun > 9 else first.slots[max(taken) + 1]
    first.builder = lambda stack, *_: math.dist((stack.x, stack.y), (lost.x, lost.y)) > 0.01
    assert len(yard.plan([SIZES[0]] * 3, first, floor(), taken).slots) == 3


@pytest.mark.parametrize("known", [1, 37])
def test_piles_it_has_not_recognised_yet_are_seen_when_their_turn_comes(known):
    """Its first look is from far off, and it knew only one of four. It stopped with an error."""
    whole = places(yard.plan([SMALL] * 110, new(), floor()).slots)
    kept = new()
    yard.plan([SMALL] * known, kept, floor())
    there = set(whole[:109])

    def judge(slots):
        full = {i for i, p in enumerate(places(slots)) if p in there}
        return full, None, full

    number = kept.next(SMALL, judge, floor())
    assert places([kept.slots[number]]) == whole[109:]


def test_a_stack_in_reach_again_is_built_as_long_as_the_pile_is_low():
    kept = new()
    whole = yard.plan([SMALL] * 4, kept, floor())
    taken = [i for i, p in enumerate(places(kept.slots)) if p in places(whole.slots)]
    kept.builder = lambda *_: False  # somebody stands there
    with pytest.raises(yard.Refused, match="as far as my arm gets"):
        kept.next(SMALL, lambda slots: (_full(kept, slots, taken), None, set(range(36))), floor())
    kept.builder = anywhere
    (slot,) = yard.plan([SMALL], kept, floor(), taken).slots
    assert places([slot]) == places(yard.plan([SMALL] * 5, new(), floor()).slots[4:])


def _full(kept, slots, taken) -> set[int]:
    there = {places([kept.slots[i]])[0] for i in taken}
    return {i for i, p in enumerate(places(slots)) if p in there}


def test_it_says_why_there_is_no_place():
    niche = floor(*(wall((0.55, s), (-3, s)) for s in (0.7, -0.7)))
    kept = new()
    yard.plan([SMALL] * 324, kept, niche)
    everything = set(range(36))
    with pytest.raises(yard.Refused, match="full"):
        kept.next(SMALL, lambda slots: (everything, None, everything), niche)


def test_a_slot_that_is_hidden_is_told_and_no_other_pile_begun():
    kept = new()
    yard.plan([SMALL] * 20, kept, floor())
    begun = len(kept.piles)
    with pytest.raises(yard.Unseen) as hidden:
        kept.next(SMALL, lambda slots: ({0}, set(), {0}), floor())
    assert kept.slots[hidden.value.number].z == 0 and len(kept.piles) == begun


def test_an_area_that_was_cleared_begins_in_the_middle_again():
    kept = new()
    yard.plan([SMALL] * 50, kept, floor())
    first = kept.next(SMALL, lambda slots: (set(), None, set()), floor())
    assert (kept.slots[first].x, kept.slots[first].y, len(kept.piles)) == (0, 0, 1)
    assert kept.next(SMALL, lambda slots: (set(), None, set()), floor()) == first  # looked again
