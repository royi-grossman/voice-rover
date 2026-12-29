"""The boxes look the way the arm expects them to."""

from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml
from PIL import Image

from rover_gazebo import cartons
from rover_gazebo import layout as layout_lib

SRC = Path(__file__).parents[2]
ITEMS = layout_lib.load(SRC / "rover_gazebo/config/warehouse.yaml")["items"]
ARM = yaml.safe_load((SRC / "rover_arm/config/arm.yaml").read_text())["arm"]["ros__parameters"]


def side_of(item) -> np.ndarray:
    """One pixel per millimetre."""
    picture = cartons.side(item, layout_lib.ITEM_SIZE)
    return np.array(picture.resize((90, 120), Image.Resampling.BOX))


@pytest.mark.parametrize("item", ITEMS, ids=lambda item: item["name"])
def test_the_arm_knows_the_colour_and_the_place_of_the_tape(item):
    hue = ARM["items.hues"][ARM["items.ids"].index(item["id"])]
    hsv = cv2.cvtColor(side_of(item), cv2.COLOR_RGB2HSV).astype(int)
    tape = np.abs((hsv[..., 0] * 2 - round(hue) + 180) % 360 - 180) < 6
    rows = np.flatnonzero(tape.mean(axis=1) > 0.95)  # all the way across
    low, high = (0.12 - v for v in ARM["item_tape"])
    assert (120 - rows.max() - 1, 120 - rows.min()) == pytest.approx(
        (low * 1000, high * 1000), abs=1
    )
    assert len(rows) == rows.max() - rows.min() + 1
    assert tape.mean(axis=1)[~np.isin(np.arange(120), rows)].max() < 0.1


@pytest.mark.parametrize("item", ITEMS, ids=lambda item: item["name"])
def test_there_is_no_code_for_the_robot_on_a_box(item):
    picture = cartons.side(item, layout_lib.ITEM_SIZE)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    for part in (picture, cartons.lid(item, layout_lib.ITEM_SIZE)):
        _, ids, _ = cv2.aruco.detectMarkers(
            np.array(part.convert("L").resize((360, 360))), dictionary
        )
        assert ids is None


def test_the_arm_knows_how_high_the_tables_are():
    for path in (SRC / "rover_gazebo/config").glob("warehouse*.yaml"):
        for table in layout_lib.load(path).get("stations", []):
            assert ARM["surfaces"] == [0.0, table["size"][2]], path.name


def test_the_arm_knows_the_boxes():
    side, _, height = layout_lib.ITEM_SIZE
    assert ARM["items.sides"] == [side] * 3 and ARM["items.heights"] == [height] * 3
    assert (ARM["items.ids"], ARM["items.names"]) == (
        [i["id"] for i in ITEMS], [i["name"] for i in ITEMS]
    )  # fmt: skip


@pytest.mark.parametrize("size", [(0.09, 0.09, 0.12), (0.12, 0.12, 0.10), (0.15, 0.15, 0.10)])
def test_there_is_only_cardboard_right_below_the_tape(size):
    item = {"id": 21, "name": "blue box", "colour": [0.05, 0.2, 0.7]}
    picture = np.asarray(cartons.side(item, size).convert("RGB")).astype(int)
    foot = cartons.pixels(cartons.BAND[0])
    below = picture[foot + cartons.pixels(0.002) : foot + cartons.pixels(0.012)]
    assert below[..., 2].max() < 160  # neither the white label nor blue tape
    assert picture[foot + cartons.pixels(0.02) :, :, 2].max() > 200  # the label is there
