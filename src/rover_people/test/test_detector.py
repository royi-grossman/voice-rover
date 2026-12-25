"""Pre- and postprocessing of the network, and the network itself where it is installed."""

import numpy as np
import pytest

from rover_people.detector import Detector, cells, decode, letterbox, model_path


def test_letterbox_keeps_the_proportions():
    image = np.full((500, 800, 3), 200, dtype=np.uint8)
    padded, scale = letterbox(image, 416, 416)
    assert padded.shape == (416, 416, 3)
    assert scale == pytest.approx(0.52)
    assert (padded[:260] == 200).all() and (padded[261:] == 114).all()


def raw(rows):
    """A network output with these (row, score, class) above zero, each 2 cells wide and high."""
    grid, stride = cells(416, 416)
    output = np.zeros((len(grid), 85), dtype=np.float32)
    output[:, 2:4] = np.log(2.0)
    for row, score, category in rows:
        output[row, 4], output[row, 5 + category] = score, 1.0
    return output, grid, stride


def test_decoding_finds_the_box_in_image_pixels():
    output, grid, stride = raw([(52 * 10 + 20, 0.8, 0)])  # stride 8, column 20, row 10
    (box,) = decode(output, grid, stride, 0.5, 0.4, 0.5)
    assert (box.left, box.top, box.right, box.bottom) == pytest.approx((304, 144, 336, 176))
    assert box.score == pytest.approx(0.8)


def test_only_people_and_each_once():
    # Two overlapping cells of the same person, a weak one and a chair (56).
    output, grid, stride = raw([(530, 0.9, 0), (3000, 0.3, 0), (1200, 0.9, 56)])
    output[531] = output[530]
    output[531, 0], output[531, 4] = -0.9, 0.7
    assert len(decode(output, grid, stride, 1.0, 0.4, 0.5)) == 1
    assert decode(np.zeros_like(output), grid, stride, 1.0, 0.4, 0.5) == []


def test_the_network_sees_nobody_in_an_empty_picture():
    try:
        path = model_path("yolox_nano")
    except FileNotFoundError:
        pytest.skip("the model is not installed")
    detector = Detector(path, 0.4)
    assert detector.detect(np.full((500, 800, 3), 120, dtype=np.uint8)) == []
