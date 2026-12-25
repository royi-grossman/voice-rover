import numpy as np

from rover_heatmap import core

ANGLES = np.linspace(-np.pi, np.pi, 360, endpoint=False)


def room(person: tuple[float, float] | None = None) -> np.ndarray:
    """A lidar at the origin in a round room of 4 m radius, optionally with a post in it."""
    ranges = np.full(360, 4.0)
    if person:
        distance = np.hypot(*person)
        off = np.angle(np.exp(1j * (ANGLES - np.arctan2(person[1], person[0]))))
        ranges[np.abs(off) < 0.2 / distance] = distance
    return ranges


def watch(heat: core.Heat, scans: int, person=None):
    moved = []
    for _ in range(scans):
        moved.append(heat.add_scan(0.0, 0.0, ANGLES, room(person)))
    return moved


def test_walls_are_never_movement():
    heat = core.Heat()
    watch(heat, 60)
    assert heat.moving.sum() == 0


def test_somebody_who_steps_in_is_found_where_they_are():
    heat = core.Heat()
    watch(heat, 12)
    x, y = watch(heat, 1, person=(2.0, 0.5))[0]
    assert len(x) > 3
    assert np.all(np.hypot(x - 2.0, y - 0.5) < 0.3)
    assert heat.moving.sum() > 0


def test_something_that_stays_is_soon_forgotten():
    heat = core.Heat()
    watch(heat, 12)
    watch(heat, 30, person=(2.0, 0.5))
    assert len(watch(heat, 1, person=(2.0, 0.5))[0][0]) == 0


def test_nothing_counts_before_the_place_was_looked_through():
    heat = core.Heat()
    watch(heat, 2)
    assert len(watch(heat, 1, person=(2.0, 0.5))[0][0]) == 0


def test_shade_cuts_to_the_used_cells_and_keeps_the_order():
    heat = np.zeros((20, 20), np.float32)
    heat[5, 7], heat[6, 9], heat[10, 10] = 2.0, 30.0, 0.1
    values, row, col = core.shade(heat, 1.0)
    assert (row, col, values.shape) == (5, 7, (2, 3))
    assert values[1, 2] == 100
    assert 0 < values[0, 0] < 100
    assert values[0, 1] == 0


def test_shade_of_nothing():
    values, row, col = core.shade(np.zeros((4, 4)), 1.0)
    assert values.shape == (1, 1) and values[0, 0] == 0


def test_robot_time_adds_up_and_outside_is_ignored():
    heat = core.Heat()
    heat.add_robot(1.0, 2.0, 0.5)
    heat.add_robot(1.0, 2.0, 0.5)
    heat.add_robot(100.0, 0.0, 0.5)
    assert heat.robot.sum() == 1.0 and heat.robot.max() == 1.0
