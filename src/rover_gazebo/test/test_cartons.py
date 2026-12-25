"""The printed boxes carry a tag that can be read, where the arm expects it."""

from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

from rover_gazebo import cartons
from rover_gazebo import layout as layout_lib

SRC = Path(__file__).parents[2]
ITEMS = layout_lib.load(SRC / "rover_gazebo/config/warehouse.yaml")["items"]
ARM = yaml.safe_load((SRC / "rover_arm/config/arm.yaml").read_text())["arm"]["ros__parameters"]


@pytest.mark.parametrize("item", ITEMS, ids=lambda item: item["name"])
def test_the_label_can_be_read(item):
    picture = cartons.side(item, layout_lib.ITEM_SIZE).resize((270, 360))
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    corners, ids, _ = cv2.aruco.detectMarkers(np.array(picture.convert("L")), dictionary)
    assert ids.ravel().tolist() == [item["id"]]
    metres = corners[0][0] / 3000
    assert np.ptp(metres[:, 0]) == pytest.approx(cartons.TAG, abs=0.0008)
    height = layout_lib.ITEM_SIZE[2] - metres[:, 1].mean()
    assert height == pytest.approx(ARM["item_tag_height"], abs=0.0008)


def test_the_arm_knows_the_size_of_the_print():
    # A little smaller than printed, see the comment in arm.yaml.
    assert 0.97 * cartons.TAG <= ARM["item_tag_size"] <= cartons.TAG
    assert ARM["item_size"] == list(layout_lib.ITEM_SIZE)
    assert (ARM["items.ids"], ARM["items.names"]) == (
        [i["id"] for i in ITEMS], [i["name"] for i in ITEMS]
    )  # fmt: skip


def test_the_lid_has_tape_in_the_colour_of_the_box():
    for item in ITEMS:
        lid = np.array(cartons.lid(item, layout_lib.ITEM_SIZE), dtype=int)
        tape = lid[int(len(lid) * 0.4)].mean(axis=0)
        assert np.argmax(tape) == np.argmax(item["colour"])
