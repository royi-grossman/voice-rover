import math
from pathlib import Path

import pytest

from rover_gazebo import layout as layout_lib
from rover_gazebo.box_placer import ALONG_MAX, INSET, Table

LAYOUT = layout_lib.load(Path(__file__).parents[1] / "config/warehouse.yaml")


@pytest.fixture
def table():
    return Table(layout_lib.stations(LAYOUT)[0])


def test_the_starting_places_are_where_the_layout_says(table):
    offsets = {i["name"]: i["offset"] for i in LAYOUT["items"]}
    for name, (x, y, underside, _) in layout_lib.item_poses(LAYOUT).items():
        along, inset = table.spot(x, y)
        assert (along, inset) == pytest.approx((offsets[name], layout_lib.ITEM_INSET))
        assert table.holds(x, y, underside)
        assert not table.refusal(along, inset, [])


def test_there_and_back(table):
    assert table.spot(*table.world(-0.17, 0.1)) == pytest.approx((-0.17, 0.1))


def test_right_is_right_for_somebody_who_faces_the_table(table):
    """The table's front looks along its yaw, so whoever faces it looks the other way."""
    x0, y0 = table.world(0.0, 0.1)
    x, y = table.world(0.2, 0.1)
    facing = table.box.yaw + math.pi
    right = (math.sin(facing), -math.cos(facing))
    assert (x - x0) * right[0] + (y - y0) * right[1] == pytest.approx(0.2)


def test_a_box_on_the_floor_or_in_the_air_is_not_on_the_table(table):
    x, y = table.world(0.0, 0.1)
    assert not table.holds(x, y, 0.0)
    assert not table.holds(x, y, table.box.size_z + 0.1)


@pytest.mark.parametrize(
    "along,inset",
    [(ALONG_MAX + 0.01, 0.08), (0.0, INSET[0] - 0.01), (0.0, 0.2), (math.nan, 0.08)],
)
def test_places_out_of_reach_are_refused(table, along, inset):
    assert "edge" in table.refusal(along, inset, [])


def test_boxes_keep_room_for_the_fingers(table):
    assert "fingers" in table.refusal(0.1, 0.08, [(0.0, 0.08)])
    assert not table.refusal(0.17, 0.08, [(0.0, 0.08)])
