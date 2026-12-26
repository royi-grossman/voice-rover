import tarfile
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

from rover_fleet.aisles import (
    PATIENCE,
    TAKES_EFFECT,
    Aisles,
    Closures,
    Traffic,
    Traveller,
)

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


STRAIGHT = [(5.0, 0.5 + 0.1 * i) for i in range(90)]  # through the aisle of hall(1.8)
PAST = [(5.0 + 0.1 * i, 0.5) for i in range(30)]


def test_a_new_goal_ends_the_waiting():
    """The aisle the old goal needed must not hold the new one up."""
    aisles, robot = hall(1.8), Traveller(at=(5.0, 0.5))
    robot.status(0.0, True, "area B")
    robot.path = STRAIGHT
    assert robot.look(aisles, 0.1, waiting=False) == 1
    robot.status(0.5, True, "area B")
    assert robot.look(aisles, 0.6, waiting=True) == 1
    robot.status(1.0, True, "area A")
    assert robot.look(aisles, 1.1, waiting=True) == 0
    robot.path = PAST
    assert robot.look(aisles, 1.2, waiting=False) == 0


def test_a_mission_that_has_died_lets_go_of_the_aisle():
    aisles, traffic = hall(1.8), Traffic()
    dead, other = Traveller(at=(5.0, 0.5)), Traveller(at=(5.0, 9.5))
    dead.status(0.0, True, "area B")
    dead.path = STRAIGHT
    other.status(0.0, True, "area A")
    other.path = STRAIGHT[::-1]

    def waits(now: float) -> str:
        wants = {"robot_1": dead.look(aisles, now, False), "robot_2": other.look(aisles, now, True)}
        return traffic.step({"robot_1": 0, "robot_2": 0}, wants)["robot_2"]

    assert waits(0.5) == "robot_1"
    other.status(4.0, True, "area A")
    assert waits(4.0) == ""


def test_a_robot_that_has_died_inside_still_stands_there():
    assert Traffic().step({"robot_1": 1, "robot_2": 0}, {"robot_2": 1})["robot_2"] == "robot_1"


def test_two_that_want_each_others_aisle_drive_out_instead_of_waiting():
    traffic = Traffic()
    waits = traffic.step({"robot_1": 1, "robot_2": 2}, {"robot_1": 2, "robot_2": 1})
    assert not any(waits.values())
    # Robot one is out first. It waits in the open, and the aisle it has left is free.
    waits = traffic.step({"robot_1": 0, "robot_2": 2}, {"robot_1": 2, "robot_2": 1})
    assert waits == {"robot_1": "robot_2", "robot_2": ""}
    waits = traffic.step({"robot_1": 0, "robot_2": 0}, {"robot_1": 2, "robot_2": 1})
    assert not any(waits.values())


def test_aisles_without_room_to_wait_in_between_are_one():
    for gap, count in ((0.8, 1), (3.0, 2)):
        cells = np.zeros((320, 200), np.int8)
        cells[[0, -1], :] = cells[:, [0, -1]] = 100
        middle, half = 160, round(gap / 2 / RESOLUTION)
        for left in (72, 118):  # an aisle of 1.8 m with a gap in its racks
            cells[60 : middle - half, left : left + 10] = 100
            cells[middle + half : 260, left : left + 10] = 100
        assert Aisles(cells, RESOLUTION, (0.0, 0.0)).count == count, gap


def closing(busy=(), until=PATIENCE + TAKES_EFFECT + 1.0):
    """Robot two waits for robot one, which is in the aisle. The closures, and when it may go."""
    closures, times = Closures(), []
    for n in range(int(until * 4)):
        if closures.step(
            n / 4, {"robot_1": 1, "robot_2": 0}, {"robot_2": 1}, {"robot_2": "robot_1"}, busy
        ):
            times.append(n / 4)
    return closures, times


def test_an_aisle_is_closed_when_somebody_only_stands_in_it():
    closures, let_go = closing(until=PATIENCE - 1.0)
    assert not closures.closed and not let_go
    closures, let_go = closing()
    assert closures.closed == {"robot_2": (1, "robot_1")}
    assert let_go == [PATIENCE + TAKES_EFFECT]


def test_whoever_works_in_an_aisle_is_waited_for():
    closures, let_go = closing(busy={"robot_1"})
    assert not closures.closed and not let_go


@pytest.mark.parametrize(("inside", "busy"), [(0, ()), (1, {"robot_1"})])
def test_a_closed_aisle_opens_when_the_other_one_leaves(inside, busy):
    closures, _ = closing()
    closures.step(100.0, {"robot_1": inside, "robot_2": 0}, {"robot_2": 0}, {"robot_2": ""}, busy)
    assert not closures.closed
