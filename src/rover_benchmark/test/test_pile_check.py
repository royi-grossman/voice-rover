"""How a pile is judged, and what the feeder puts on the table."""

import math

import pytest

from rover_arm import piling
from rover_benchmark import judge, pile_check
from rover_stacking import pile

SAME = {"items.sides": [0.09] * 3, "items.heights": [0.12] * 3, "items.weights": [0.35] * 3,
        "pile": [9, 9, 9]}  # fmt: skip


def planned(arm: dict) -> list:
    keys = ("items.sides", "items.heights", "items.weights", "pile")
    return piling.plan(*(arm[key] for key in keys), 0.5, 0.32)


def standing(slots: list, frame: pile.Frame) -> dict:
    return {
        f"box {i}": (*frame.out(s.x, s.y), s.z, frame.yaw + math.pi / 2, 0.0)
        for i, s in enumerate(slots)
    }


@pytest.mark.parametrize("arm", [SAME, pile_check.MIXED], ids=["same", "mixed"])
def test_a_pile_as_planned_passes_wherever_it_stands(arm):
    slots = planned(arm)
    square = pile.Frame(0.45, -7.75, 0.0)
    result = pile_check.score(slots, square, standing(slots, pile.Frame(0.46, -7.74, 0.03)))
    assert result["furthest_from_slot_mm"] < 1 and result["largest_turn_deg"] == 0
    assert result["pile_from_square_mm"] == pytest.approx(14, abs=1.5)
    assert result["gaps_mm"] == pytest.approx([8, 8], abs=0.5)
    assert judge.straight(result) and judge.straight(result, mixed=True)


def test_a_box_beside_its_slot_and_one_that_is_askew_do_not():
    slots, square = planned(SAME), pile.Frame(0.45, -7.75, 0.0)
    stands = standing(slots, square)
    x, y, z, yaw, tilt = stands["box 7"]
    beside = pile_check.score(slots, square, stands | {"box 7": (x + 0.02, y, z, yaw, tilt)})
    assert not judge.straight(beside) and judge.straight(beside, mixed=True)
    askew = pile_check.score(slots, square, stands | {"box 7": (x, y, z, yaw + 0.05, tilt)})
    assert not judge.straight(askew) and not judge.straight(askew, mixed=True)


def test_neighbours_differ_in_colour_and_every_slot_gets_a_box_of_its_size():
    slots = planned(SAME)
    kinds = pile_check.feed(slots, SAME, mixed=False)
    assert [kinds.count(i) for i in range(3)] == SAME["pile"]
    for a, i in zip(slots, kinds, strict=True):
        for b, j in zip(slots, kinds, strict=True):
            beside = math.dist((a.x, a.y, a.z), (b.x, b.y, b.z)) < 0.125
            assert a is b or not beside or i != j
    kinds = pile_check.feed(planned(pile_check.MIXED), pile_check.MIXED, mixed=True)
    assert [kinds.count(i) for i in range(3)] == pile_check.MIXED["pile"]
