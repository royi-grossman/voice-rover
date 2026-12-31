import math

import pytest

from rover_benchmark import spots
from rover_benchmark.arm_check import ArmCheck
from rover_benchmark.sim import load_layout

SIGNS = {s["name"]: s for s in load_layout()["signs"]}


def test_before_a_square_the_robot_is_meant_to_stop_further_back():
    x, y, _ = SIGNS["area b"]["pose"]
    assert spots.stops(SIGNS["area b"]) == [pytest.approx((x, y + 1.5), abs=1e-3)]
    x, y, _ = SIGNS["charging station"]["pose"]
    faces = spots.stops(SIGNS["charging station"])  # two of them, and no square
    assert sorted(faces, key=lambda p: p[1]) == [
        pytest.approx((x, y - 0.8), abs=1e-3),
        pytest.approx((x, y + 0.8), abs=1e-3),
    ]


def check(**items) -> ArmCheck:
    node = ArmCheck.__new__(ArmCheck)
    node.layout, node.brought = load_layout(), {}
    node.items = {name: (*at, 0.0, 1.0) for name, at in items.items()}
    node.turns = dict.fromkeys(items, 0.0)
    return node


def test_a_box_on_a_square_is_judged_by_its_own_slot():
    """Where two boxes stood when `deliver` failed, the second 0.402 m from the middle."""
    node = check(red=(1.00, -7.43), blue=(1.10, -7.82))
    red, blue = node.well_placed("red", "area b"), node.well_placed("blue", "area b")
    assert red["ok"] and blue["ok"] and blue["from_slot_mm"] < 5
    assert blue["off_target_m"] == pytest.approx(0.40, abs=0.01)


@pytest.mark.parametrize("at", [(1.10, -7.80), (1.00, -7.43), (1.00, -7.82)])
def test_the_second_box_anywhere_else_on_the_square_is_not_well_placed(at):
    node = check(red=(1.00, -7.43), blue=at)
    node.well_placed("red", "area b")
    result = node.well_placed("blue", "area b")
    assert not result["ok"] and result["off_target_m"] <= 0.402


def test_an_askew_box_is_not_well_placed():
    node = check(red=(1.00, -7.43))
    node.turns["red"] = math.radians(3)
    assert not node.well_placed("red", "area b")["ok"]


def test_before_a_sign_without_a_square_the_old_limit_stays():
    x, y, _ = SIGNS["charging station"]["pose"]
    node = check(red=(x + 0.3, y + 0.22), blue=(x + 0.45, y + 0.22))
    assert node.well_placed("red", "charging station")["ok"]
    assert not node.well_placed("blue", "charging station")["ok"]
