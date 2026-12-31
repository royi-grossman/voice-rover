"""Where the robot is meant to stop before a sign, and where each box belongs: for judging only."""

import math
from functools import cache
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

from rover_arm import piling
from rover_gazebo import layout as layout_lib
from rover_stacking import pile
from rover_stacking import yard as yards


@cache
def parameters(package: str, file: str) -> dict:
    config = Path(get_package_share_directory(package)) / "config" / file
    return next(iter(yaml.safe_load(config.read_text()).values()))["ros__parameters"]


def has_square(sign: dict) -> bool:
    """Whether boxes are piled up on a painted square before it."""
    return sign["id"] in parameters("rover_places", "places.yaml")["pile_tags"]


def stops(sign: dict) -> list[tuple[float, float]]:
    """Where the robot is meant to stand, one point for each face of the sign: before a square it
    leaves room for the piles."""
    p = parameters("rover_places", "places.yaml")
    room = p["pile_ahead"] + p["pile_room"]
    return layout_lib.before(sign, room if has_square(sign) else p["standing_distance"])


def square(sign: dict) -> pile.Frame:
    """The painted square before a sign. Its x goes towards the sign."""
    ((x, y),) = layout_lib.before(sign, parameters("rover_places", "places.yaml")["pile_ahead"])
    return pile.Frame(x, y, sign["pose"][2] + math.pi)


def planned(arm: dict, kinds: list[int], left: bool = True) -> list[pile.Slot]:
    """The slots for boxes of these kinds, one after the other, before a wall and nothing else.
    `left`: whether there is room for piles on the left of the square."""
    sizes = arm["items.sides"], arm["items.heights"], arm["items.weights"]
    boxes = [
        pile.Box(side, side, height, weight) for side, height, weight in zip(*sizes, strict=True)
    ]
    y = np.arange(-4, 4, 0.03)
    things = np.column_stack((np.full_like(y, 0.6), y))
    new = piling.new_yard(*sizes, arm["pile_height"])
    if not left:
        things = np.vstack((things, LEFT_TAKEN))
    return yards.plan([boxes[kind] for kind in kinds], new, yards.Floor(things)).slots


LEFT_TAKEN = (0.40, 0.70)  # m, something stands here: no room for a strip on this side


def ways_to_plan(arm: dict, kinds: list[int]) -> list[list[pile.Slot]]:
    """Beside a full square the robot begins on the left or on the right, whichever side it knows to
    be free. So there are two right plans then, but each run has to follow one of them."""
    plan = planned(arm, kinds)
    edge = 0.5  # m, from the middle of the square: beyond its piles
    return [plan, planned(arm, kinds, left=False)] if any(abs(s.y) > edge for s in plan) else [plan]


def from_slot(sign: dict, number: int, x: float, y: float) -> float:
    """m from the slot that the plan has for the box with this number, from 0, in the square."""
    arm = parameters("rover_arm", "arm.yaml")
    slot = planned(arm, [0] * (number + 1))[number]
    return math.dist((x, y), square(sign).out(slot.x, slot.y))
