import math
from pathlib import Path

import pytest
import yaml

from rover_inventory import core

ROOT = Path(__file__).parents[2]


def square(u, v, half_width, half_height):
    return [
        (u - half_width, v - half_height),
        (u + half_width, v - half_height),
        (u + half_width, v + half_height),
        (u - half_width, v + half_height),
    ]


def test_locates_a_label_head_on_and_from_the_side():
    camera = (500.0, 500.0, 400.0, 250.0)
    assert core.locate(square(400, 250, 20, 20), 0.16, *camera) == pytest.approx((0, 0, 2.0))
    for half_width in (10, 30):  # narrower or, off to the side, wider than it is high
        x, _, z = core.locate(square(500, 250, half_width, 20), 0.16, *camera)
        assert (x, z) == pytest.approx((0.4, 2.0))


def test_listed_after_enough_sightings_and_moves_with_its_stock():
    stock = core.Stock({30: "drills"}, min_sightings=3)
    assert not stock.see(30, 1.0, 1.0, 2.0, 1.0)
    assert not stock.see(30, 1.1, 1.0, 2.0, 2.0)
    assert stock.listed() == []
    assert stock.see(30, 1.2, 1.0, 2.0, 3.0)
    assert stock.listed()[0].x == pytest.approx(1.1)
    stock.see(30, 8.0, 1.0, 2.0, 4.0)
    assert stock.listed() == []


def test_ignores_other_tags_and_nonsense():
    stock = core.Stock({30: "drills"}, min_sightings=1)
    assert not stock.see(1, 0.0, 0.0, 1.0, 0.0)
    assert not stock.see(30, float("nan"), 0.0, 1.0, 0.0)


def test_says_where():
    places = [("area A", 0.0, 0.0), ("area B", 10.0, 0.0)]
    assert core.nearest(8.0, 0.0, places) == "2 metres from area B"
    assert core.nearest(0.2, 0.0, places) == "at area A"
    assert core.nearest(1.0, 0.0, []) == ""


def test_every_label_in_the_world_has_a_name_and_no_sign_shares_its_number():
    world = yaml.safe_load((ROOT / "rover_gazebo/config/warehouse.yaml").read_text())
    config = yaml.safe_load((ROOT / "rover_inventory/config/inventory.yaml").read_text())
    named = config["inventory"]["ros__parameters"]
    labels = {label["id"] for label in world["labels"]}
    assert labels == set(named["label_ids"])
    assert len(named["label_names"]) == len(labels)
    assert not labels & {t["id"] for key in ("signs", "stations", "items") for t in world[key]}


def test_answers_where_something_is():
    stock = core.Stock({30: "drills", 31: "paint"}, min_sightings=1)
    stock.see(30, 8.0, 0.0, 1.0, 0.0)
    places = [("area B", 10.0, 0.0)]
    said, found = core.answer("drill", stock.all(), places)
    assert (said, found) == ("The drills are 2 metres from area B.", "drills")
    assert core.answer("paint", stock.all(), places) == ("I have not seen the paint yet.", "")
    assert core.answer("unicorn", stock.all(), places) == ("I don't keep track of unicorn.", "")
    assert core.answer("area B", stock.all(), places)[0] == "area B is marked on the map."


def test_stands_in_front_of_the_label_and_looks_at_it():
    stock = core.Stock({30: "drills"}, min_sightings=1)
    stock.see(30, 2.0, 1.0, 1.0, 0.0)
    assert core.standing(stock.listed()[0]) is None
    stock.face(30, 0.0, 0.2)  # too steep a view to count
    assert core.standing(stock.listed()[0]) is None
    stock.face(30, 0.0, 1.0)
    assert core.standing(stock.listed()[0]) == pytest.approx((2.0, 1.9, -math.pi / 2))


def test_says_whether_it_is_still_there():
    assert core.arrived("gloves", 12.0, 10.0) == "Here are the gloves."
    assert core.arrived("paint", 8.0, 10.0) == "I can't see the paint here."
