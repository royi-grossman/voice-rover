import tarfile
from pathlib import Path

import cv2
import numpy as np
import yaml

from rover_fleet.aisles import Aisles, Traffic

RESOLUTION = 0.05


def hall(width: float) -> Aisles:
    """10 x 10 m with two racks, 6 m long, and an aisle of this width between them (x = 5)."""
    cells = np.zeros((200, 200), np.int8)
    cells[[0, -1], :] = cells[:, [0, -1]] = 100
    half = round(width / 2 / RESOLUTION)
    for left in (100 - half - 10, 100 + half):
        cells[40:160, left : left + 10] = 100
    return Aisles(cells, RESOLUTION, (0.0, 0.0))


def test_an_aisle_too_narrow_for_two_is_found():
    for width in (1.8, 2.0):
        aisles = hall(width)
        assert aisles.count == 1
        assert aisles.at(5.0, 5.0) == 1
        assert aisles.at(5.0, 1.0) == aisles.at(1.5, 5.0) == 0
        assert aisles.at(-3.0, 50.0) == 0


def test_a_wide_aisle_is_none():
    assert hall(2.6).count == 0


def test_noise_on_open_floor_makes_no_aisle():
    cells = np.zeros((200, 200), np.int8)
    cells[100, 40::30] = 100
    assert Aisles(cells, RESOLUTION, (0.0, 0.0)).count == 0


def test_the_aisle_ahead():
    aisles = hall(1.8)
    straight = [(5.0, 0.5 + 0.1 * i) for i in range(90)]
    assert aisles.ahead(5.0, 0.5, straight) == 1
    assert aisles.ahead(5.0, 0.5, straight[:8]) == 0  # ends before it
    assert aisles.ahead(5.0, 5.0, straight) == 0  # in it already
    assert aisles.ahead(5.0, 9.5, straight) == 0  # behind it
    past = [(0.5 + 0.1 * i, 1.0) for i in range(90)]
    assert aisles.ahead(4.0, 1.0, past) == 0
    assert aisles.ahead(5.0, 0.5, []) == 0


def test_whoever_is_in_it_goes_first():
    traffic = Traffic()
    assert traffic.step({"robot_1": 0, "robot_2": 3}, {"robot_1": 3}) == {
        "robot_1": "robot_2",
        "robot_2": "",
    }
    assert traffic.step({"robot_1": 0, "robot_2": 0}, {"robot_1": 3})["robot_1"] == ""


def test_first_come_and_the_lower_number_at_the_same_moment():
    traffic = Traffic()
    nowhere = {"robot_1": 0, "robot_2": 0}
    traffic.step(nowhere, {"robot_2": 3})
    assert traffic.step(nowhere, {"robot_1": 3, "robot_2": 3})["robot_1"] == "robot_2"
    waits = Traffic().step(nowhere, {"robot_1": 3, "robot_2": 3})
    assert waits == {"robot_1": "", "robot_2": "robot_1"}


def test_two_aisles_do_not_block_each_other():
    waits = Traffic().step({"robot_1": 1, "robot_2": 0}, {"robot_2": 2})
    assert not any(waits.values())


def test_the_aisle_between_the_racks_is_found_in_a_real_map(tmp_path):
    """The map a robot made of the large hall, which rover_fleet starts on."""
    archive = Path(__file__).parents[1] / "maps/warehouse_large.tar.xz"
    with tarfile.open(archive) as packed:
        packed.extractall(tmp_path, filter="data")
    folder = tmp_path / "warehouse_large"
    info = yaml.safe_load((folder / "map.yaml").read_text())
    picture = cv2.imread(str(folder / info["image"]), cv2.IMREAD_UNCHANGED)[::-1]
    cells = np.full(picture.shape, -1, np.int8)
    cells[picture > 250], cells[picture < 5] = 0, 100
    aisles = Aisles(cells, info["resolution"], tuple(info["origin"][:2]))
    # Between racks 1 and 2, 1.8 m wide; the map begins where the robot was switched on.
    assert aisles.at(-4.1 + 6.2, 5.3 + 10.6) > 0
    # Between racks 3 and 4, 2.6 m wide, and the open floor in the middle.
    assert aisles.at(0.2 + 6.2, 6.0 + 10.6) == 0
    assert aisles.at(0.0 + 6.2, -1.0 + 10.6) == 0
