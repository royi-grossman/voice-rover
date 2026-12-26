import numpy as np
import pytest

neighbours = pytest.importorskip("rover_fleet.neighbours")


def test_the_mask_is_full_in_the_middle_and_fades():
    cells = neighbours.mask(0.5)
    row = cells[cells.shape[0] // 2]
    middle = len(row) // 2
    assert row[middle] == 100
    assert row[0] < 20
    assert all(np.diff(row[middle:].astype(int)) <= 0)
    assert (cells == cells.T).all()


def test_the_robot_is_never_inside_what_its_planner_must_avoid():
    far, near = neighbours.lethal_radius(5.0), neighbours.lethal_radius(0.7)
    assert far == pytest.approx(0.85)
    assert near < 0.7 - neighbours.CELL
    assert neighbours.lethal_radius(0.0) == 0.0


def test_the_outline_turns_with_the_robot():
    points = neighbours.outline(2.0, 1.0, np.pi / 2)
    assert np.ptp(points[:, 0]) == pytest.approx(2 * neighbours.HALF_WIDTH)
    assert np.ptp(points[:, 1]) == pytest.approx(2 * neighbours.HALF_LENGTH)
    assert points[:, :2].mean(axis=0) == pytest.approx((2.0, 1.0))


def test_two_robots_that_meet_avoid_opposite_sides():
    one, two = (0.0, 0.0), (4.0, 0.0)
    ones = neighbours.wrong_side(one, two, (-0.5, 0.0))
    twos = neighbours.wrong_side(two, one, (0.5, 0.0))
    assert ones[1] > 0.5 and twos[1] < -0.5  # each its own left, so both keep right
    assert ones[0] == pytest.approx(0.0)


@pytest.mark.parametrize("velocity", [(0.0, 0.0), (0.5, 0.0), (0.0, 0.5)])
def test_no_side_is_wrong_when_it_does_not_come_towards_me(velocity):
    assert neighbours.wrong_side((0.0, 0.0), (4.0, 0.0), velocity) == (0.0, 0.0)


def test_the_wrong_side_costs_but_is_not_forbidden():
    cells = neighbours.mask(0.4, (0.0, 0.8))
    middle = cells.shape[0] // 2
    above, below = cells[middle + 7, middle], cells[middle - 7, middle]
    assert 80 <= above <= 90
    assert below < 50
    assert (cells == 100).sum() == (neighbours.mask(0.4) == 100).sum()
