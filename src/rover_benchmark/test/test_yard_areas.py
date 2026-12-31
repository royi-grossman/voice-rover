"""How many boxes find a place in the areas of the two halls, with everything that stands there."""

import math
from pathlib import Path

import numpy as np
import pytest

from rover_arm import piling
from rover_gazebo import layout as layout_lib
from rover_stacking import pile, yard

CONFIG = Path(__file__).parents[2] / "rover_gazebo/config"
BOX = pile.Box(0.09, 0.09, 0.12, 0.35)
AHEAD, HIGHEST = 0.55, 0.5  # m, as in arm.yaml


def areas() -> dict[str, yard.Floor]:
    found = {}
    for hall in ("warehouse", "warehouse_large"):
        layout = layout_lib.load(CONFIG / f"{hall}.yaml")
        things = []
        for box in [*layout_lib.all_boxes(layout), *layout_lib.stations(layout)]:
            n, m = (math.ceil(size / 0.04) + 1 for size in (box.size_x, box.size_y))
            x, y = np.linspace(-0.5, 0.5, n) * box.size_x, np.linspace(-0.5, 0.5, m) * box.size_y
            ends = np.full(m, 0.5 * box.size_x), np.full(n, 0.5 * box.size_y)
            edge = np.concatenate(
                [np.column_stack((x, s * ends[1])) for s in (-1, 1)]
                + [np.column_stack((s * ends[0], y)) for s in (-1, 1)]
            )
            things.append(np.column_stack(pile.Frame(box.x, box.y, box.yaw).out(*edge.T)))
        things = np.concatenate(things)
        for sign in layout["signs"]:
            if sign.get("two_sided"):
                continue
            x, y, yaw = sign["pose"]
            square = pile.Frame(*layout_lib.before(sign, AHEAD)[0], yaw + math.pi)
            seen = np.column_stack(square.into(things[:, 0], things[:, 1]))
            seen = seen[(abs(seen[:, 1]) < 4) & (seen[:, 0] > -4) & (seen[:, 0] < 0.7)]
            found[f"{hall} {sign['label']}"] = yard.Floor(seen)
    return found


AREAS = areas()


def new() -> yard.Yard:
    return piling.new_yard([0.09], [0.12], [0.35], HIGHEST)


@pytest.mark.parametrize("area", AREAS)
def test_the_square_of_every_area_takes_324_boxes(area):
    planned = yard.plan([BOX] * 324, new(), AREAS[area])
    assert (len(planned.slots), planned.left_out) == (324, [])


def test_every_hall_has_room_for_1000_boxes():
    for hall in ("warehouse", "warehouse_large"):
        places = [
            len(yard.plan([BOX] * 400, new(), floor).slots)
            for area, floor in AREAS.items()
            if area.split()[0] == hall
        ]
        assert sum(places) >= 1000, places
