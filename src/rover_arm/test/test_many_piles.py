"""Many piles as this robot builds them: is every box in reach when its turn comes?"""

import math
import time
from dataclasses import replace

import numpy as np
import pytest

from rover_arm import kinematics, piling
from rover_arm.approach import BUMPER, CORNER, REACH, Pose
from rover_stacking import pile, yard

SMALL = pile.Box(0.09, 0.09, 0.12, 0.35)
SIZES = [pile.Box(0.15, 0.15, 0.10, 0.9), pile.Box(0.12, 0.12, 0.10, 0.6), SMALL]
HIGHEST = 0.5


def wall(a, b) -> np.ndarray:
    return np.linspace(a, b, math.ceil(math.dist(a, b) / 0.04) + 1)


BEHIND = wall((0.55, -4), (0.55, 4))
ROOMS = {
    "open": [],
    "wall to the left": [wall((0.55, 0.7), (-3, 0.7))],
    "wall close by": [wall((0.55, 0.5), (-3, 0.5))],
    "walls on both sides": [wall((0.55, s), (-3, s)) for s in (1.0, -1.0)],
    "corridor": [wall((-1.6, -4), (-1.6, 4))],
}


def planned(boxes, room: str = "open") -> tuple[yard.Plan, yard.Floor]:
    floor = yard.Floor(np.concatenate([BEHIND, *ROOMS[room]]))
    sizes = zip(*((b.length, b.height, b.weight) for b in dict.fromkeys(boxes)), strict=True)
    return yard.plan(boxes, piling.new_yard(*sizes, HIGHEST), floor), floor


def outline(slots) -> np.ndarray:
    low, high = pile.edges(slots)
    share = np.array([(a, b) for a in (0, 0.5, 1) for b in (0, 0.5, 1)])
    return (low[:, None, :2] + share * (high - low)[:, None, :2]).reshape(-1, 2)


def standing(slots, others: list[yard.Pile]) -> list[yard.Stack]:
    """How high the stacks of other piles are by then."""
    tops: dict[tuple, int] = {}
    for s in slots:
        tops[s.x, s.y] = tops.get((s.x, s.y), 0) + 1
    return [
        replace(s, layers=tops[s.x, s.y]) for p in others for s in p.stacks if (s.x, s.y) in tops
    ]


@pytest.mark.parametrize(
    ("boxes", "room"),
    [([SMALL] * 1000, "open"), *(([SMALL] * 324, room) for room in ROOMS), (SIZES * 60, "open")],
)
def test_every_box_is_in_reach_when_its_turn_comes(boxes, room):
    """Worked out again here from the boxes that stand by then, not from what was planned."""
    begin = time.monotonic()
    plan, floor = planned(boxes, room)
    assert time.monotonic() - begin < 30  # 4 s here, if nothing else runs
    for pile_ in plan.piles:
        for stack in pile_.stacks:
            numbers = [i for i, s in enumerate(plan.slots) if (s.x, s.y) == (stack.x, stack.y)]
            for number in {*numbers[:1], *numbers[-1:]} - {0}:
                others = standing(plan.slots[:number], [p for p in plan.piles if p is not pile_])
                stand, _ = next(piling.stands(stack, pile_.stacks, others, floor))
                ahead, left = stand.into(stack.x, stack.y)
                assert left == pytest.approx(0) and ahead - kinematics.BASE_X <= REACH[1] + 1e-6
                there = np.concatenate([outline(plan.slots[:number]), floor.things])
                x, y = stand.into(there[:, 0], there[:, 1])
                assert not ((x > 0) & (x < BUMPER[0]) & (abs(y) < BUMPER[1])).any()
                assert np.hypot(x, y).min() > CORNER
                height = stack.box.height
                over = max(s.top for s in plan.slots[: number + 1]) + piling.CARRIED + height
                for z in (plan.slots[number].top, over):
                    assert kinematics.reach_down(ahead, 0.0, z)


def test_nothing_of_the_square_is_out_of_reach_with_room_beside_it():
    for room in ("open", "wall to the left", "walls on both sides", "corridor"):
        plan, _ = planned([SMALL] * 324, room)
        assert (len(plan.slots), plan.left_out) == (324, []), room


def test_near_a_wall_the_far_corner_is_left_out():
    """The box in the middle leaves no way for the robot between itself and the wall."""
    plan, _ = planned([SMALL] * 324, "wall close by")
    out = {(round(s.x, 2), round(s.y, 2)) for s in plan.left_out}
    assert out == {(0.39, 0.39), (0.39, 0.29), (0.29, 0.39), (0.29, 0.29)}


def test_behind_the_first_box_it_reaches_over_one_layer_only():
    """The box in the middle belongs to a pile whose turn comes after the row at the wall."""
    slots = planned([SMALL] * 324)[0].slots
    behind = [i for i, s in enumerate(slots) if s.z == 0 and s.x > 0.09 and abs(s.y) < 0.15]
    assert len(behind) == 12
    in_front = [s.top for s in slots[: max(behind)] if s.x < 0.05]
    assert in_front == [pytest.approx(0.12)]


def test_the_arm_does_not_come_down_through_a_pile():
    """Between two full piles there is room for the arm only along them."""
    stack = yard.Stack(0.0, 0.0, SMALL, 4)
    beside = [yard.Stack(x, s * 0.098, SMALL, 4) for x in (0.0, -0.098, -0.196) for s in (1, -1)]
    floor = yard.Floor(BEHIND)
    turned = {round(math.degrees(p.yaw)) for p, _ in piling.stands(stack, [stack], beside, floor)}
    assert 0 in turned and max(map(abs, turned)) < 20
    alone = [abs(math.degrees(p.yaw)) for p, _ in piling.stands(stack, [stack], [], floor)]
    assert max(alone) > 40


def test_the_tag_is_read_over_the_piles():
    full = [yard.Stack(0.392, y, SMALL, 4) for y in np.arange(-4, 5) * 0.098]
    assert piling._reads(Pose(-0.4, 0.0, 0.0), full)
    higher = [yard.Stack(s.x, s.y, SMALL, 7) for s in full]
    assert not piling._reads(Pose(-0.9, 0.0, 0.0), higher)
    assert not piling._reads(Pose(0.0, 2.2, 0.0), [])  # from the side
