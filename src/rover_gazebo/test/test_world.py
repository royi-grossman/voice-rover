import xml.etree.ElementTree as ElementTree
from pathlib import Path

from rover_gazebo import layout as layout_lib
from rover_gazebo import world_gen

LAYOUT = layout_lib.load(Path(__file__).parents[1] / "config" / "warehouse.yaml")


def test_world_is_well_formed_and_complete(tmp_path):
    root = ElementTree.parse(world_gen.generate(LAYOUT, tmp_path)).getroot()
    names = {model.get("name") for model in root.iter("model")}
    assert {f"sign_{i}" for i in range(5)} <= names
    assert {person["name"] for person in LAYOUT["people"]} <= names


def test_low_obstacles_are_below_the_lidar():
    assert all(box.size_z < 0.22 for box in layout_lib.boxes(LAYOUT, "low_obstacles"))


def test_people_routes_are_clear_of_obstacles():
    for person in LAYOUT["people"]:
        (x0, y0), (x1, y1) = person["route"]
        for i in range(101):
            x, y = x0 + (x1 - x0) * i / 100, y0 + (y1 - y0) * i / 100
            assert min(box.distance(x, y) for box in layout_lib.all_boxes(LAYOUT)) > 0.3
