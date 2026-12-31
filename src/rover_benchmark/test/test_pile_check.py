"""How a pile is judged, and what the feeder puts on the table."""

import math

import pytest
import rclpy

from rover_benchmark import judge, pile_check, spots
from rover_benchmark.arm_check import ArmCheck
from rover_benchmark.scenario import Scenario, StepFailed
from rover_benchmark.sim import load_layout
from rover_stacking import pile

ARM = {"items.sides": [0.09] * 3, "items.heights": [0.12] * 3, "items.weights": [0.35] * 3,
       "pile_height": 0.5}  # fmt: skip
SAME = pile_check.planned(ARM, [0] * 50)
MIXED = pile_check.planned(ARM | pile_check.MIXED, pile_check.shuffled(1))


def standing(slots: list, frame: pile.Frame) -> dict:
    return {
        f"box {i}": (*frame.out(s.x, s.y), s.z, frame.yaw + math.pi / 2, 0.0)
        for i, s in enumerate(slots)
    }


@pytest.mark.parametrize("slots", [SAME, MIXED], ids=["same", "mixed"])
def test_piles_as_planned_pass_wherever_they_stand(slots):
    square = pile.Frame(0.45, -7.75, 0.0)
    result = pile_check.score(slots, square, standing(slots, pile.Frame(0.46, -7.74, 0.03)))
    assert result["furthest_from_slot_mm"] < 1 and result["largest_turn_deg"] == 0
    assert result["pile_from_square_mm"] == pytest.approx(14, abs=1.5)
    assert result["gaps_mm"][0] == pytest.approx(8, abs=0.5)
    assert judge.straight(result) == (slots is SAME) and judge.straight(result, mixed=True)


def test_a_box_beside_its_slot_and_one_that_is_askew_do_not():
    slots, square = SAME, pile.Frame(0.45, -7.75, 0.0)
    stands = standing(slots, square)
    x, y, z, yaw, tilt = stands["box 7"]
    beside = pile_check.score(slots, square, stands | {"box 7": (x + 0.02, y, z, yaw, tilt)})
    assert not judge.straight(beside) and not judge.straight(beside, mixed=True)
    askew = pile_check.score(slots, square, stands | {"box 7": (x, y, z, yaw + 0.05, tilt)})
    assert not judge.straight(askew) and not judge.straight(askew, mixed=True)


def test_a_new_row_may_begin_on_either_side_but_only_on_one():
    """With 323 boxes standing the robot began on the right, and the check knew only the left."""
    square = pile.Frame(1.0, -7.43, -math.pi / 2)
    left, right = plans = spots.ways_to_plan(ARM, [0] * 327)
    assert left[:324] == right[:324]
    assert all(s.y > 0.44 for s in left[324:]) and all(s.y < -0.44 for s in right[324:])
    # Where it set down the first two.
    assert [(s.x, s.y) for s in right[324:326]] == [
        pytest.approx(at, abs=0.001) for at in ((0.392, -0.490), (0.392, -0.588))
    ]
    for number, plan in enumerate(plans):
        result = pile_check.best_score(plans, square, standing(plan, square))
        assert judge.straight(result) and result["plan"] == number
    both = standing(right, square) | {"box 326": standing(left, square)["box 326"]}
    assert not judge.straight(pile_check.best_score(plans, square, both))
    x, y, *rest = standing(right, square)["box 326"]
    off = standing(right, square) | {"box 326": (x + 0.02, y, *rest)}
    assert not judge.straight(pile_check.best_score(plans, square, off))


def test_neighbours_differ_in_colour():
    kinds = pile_check.colours(SAME)
    assert set(kinds) == {0, 1, 2}
    for a, i in zip(SAME, kinds, strict=True):
        for b, j in zip(SAME, kinds, strict=True):
            beside = math.dist((a.x, a.y, a.z), (b.x, b.y, b.z)) < 0.125
            assert a is b or not beside or i != j


def test_the_sizes_come_in_any_order_and_all_find_a_place():
    kinds = pile_check.shuffled(1)
    assert [kinds.count(i) for i in range(3)] == pile_check.COUNTS and kinds != sorted(kinds)
    sides = pile_check.MIXED["items.sides"]
    assert [s.size[0] for s in MIXED] == [sides[kind] for kind in kinds]


@pytest.mark.parametrize("standing, number", [(0, 15), (100, 15), (200, 19), (300, 27)])
def test_a_yard_check_finishes_a_pile_and_begins_the_next(standing, number):
    assert pile_check.boxes_for(standing, ARM) == number


def test_when_its_time_is_over_the_check_ends_and_still_looks_at_all_boxes(monkeypatch):
    """The run with 300 boxes was stopped from outside and left no report."""
    monkeypatch.setattr(ArmCheck, "spin_until", lambda _, condition, limit: condition())
    check = pile_check.PileCheck.__new__(pile_check.PileCheck)
    check.ends = math.inf
    assert check.spin_until(lambda: True, 1.0)
    check.ends = 0.0
    with pytest.raises(StepFailed, match="time"):
        check.spin_until(lambda: True, 1.0)
    assert check.spin_until(lambda: True, 1.0)


def test_the_check_keeps_the_attributes_of_the_scenario_as_they_are():
    """It called its plans like a counter of the scenario, and the first path of Nav2 ended it."""
    rclpy.init(domain_id=61)
    plain, check = Scenario(load_layout()), pile_check.PileCheck(load_layout(), [SAME], 1)
    kinds = [{k: type(v) for k, v in vars(node).items()} for node in (plain, check)]
    changed = {name for name in kinds[0] if kinds[1].get(name) is not kinds[0][name]}
    plain.destroy_node(), check.destroy_node()
    rclpy.shutdown()
    assert changed == set()
