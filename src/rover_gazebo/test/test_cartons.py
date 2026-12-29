"""The label of a box stays clear of its tape: there the arm checks that it sees cardboard."""

import numpy as np
import pytest

from rover_gazebo import cartons


@pytest.mark.parametrize("size", [(0.09, 0.09, 0.12), (0.12, 0.12, 0.10), (0.15, 0.15, 0.10)])
def test_there_is_only_cardboard_right_below_the_tape(size):
    item = {"id": 21, "name": "blue box", "colour": [0.05, 0.2, 0.7]}
    picture = np.asarray(cartons.side(item, size).convert("RGB")).astype(int)
    foot = cartons.pixels(cartons.BAND[0])
    below = picture[foot + cartons.pixels(0.002) : foot + cartons.pixels(0.012)]
    assert below[..., 2].max() < 160  # neither the white label nor blue tape
    assert picture[foot + cartons.pixels(0.02) :, :, 2].max() > 200  # the label is there
