import math

import numpy as np

from rover_lookout import core

CAMERA = np.array([0.0, 0.0, 0.25])


def floor(without=None):
    x, y = np.meshgrid(np.arange(0.4, 2.8, 0.03), np.arange(-1.0, 1.0, 0.03))
    points = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size)])
    if without is not None:  # what a carton hides
        points = points[(np.abs(points[:, 1] - without[1]) > 0.17) | (points[:, 0] < without[0])]
    return points


def carton(x, y):
    a, b = np.meshgrid(np.arange(-0.17, 0.17, 0.02), np.arange(0.07, 0.2, 0.02))
    return np.column_stack([np.full(a.size, x), y + a.ravel(), b.ravel()])


def looks(watch, *things, times=6, people=None):
    found = []
    for _ in range(times):
        found += watch.look(np.vstack(things), CAMERA, people)
    return found


def test_a_carton_on_floor_that_was_empty_is_reported_once():
    watch = core.Floor()
    assert looks(watch, floor()) == []
    [thing] = looks(watch, floor((1.6, 0.3)), carton(1.6, 0.3), times=12)
    assert math.dist(thing.position, (1.6, 0.3)) < 0.1


def test_another_side_of_the_same_carton_is_not_news():
    watch = core.Floor()
    looks(watch, floor())
    assert len(looks(watch, carton(1.6, 0.3))) == 1
    assert looks(watch, carton(1.9, 0.35)) == []


def test_what_was_there_from_the_start_is_not_news():
    watch = core.Floor()
    assert looks(watch, floor((1.6, 0.3)), carton(1.6, 0.3), times=12) == []


def test_it_takes_several_looks_which_may_be_apart():
    watch = core.Floor()
    looks(watch, floor())
    assert looks(watch, carton(1.6, 0.3), times=core.CONFIRM - 1) == []
    looks(watch, floor(), times=1)  # gone again: something passing by
    assert looks(watch, carton(1.6, 0.3), times=core.CONFIRM - 1) == []


def test_looks_from_two_passes_add_up():
    watch = core.Floor()
    looks(watch, floor())
    assert looks(watch, carton(1.6, 0.3), times=2) == []
    ground = floor()
    looks(watch, ground[np.abs(ground[:, 1] - 0.3) > 0.4])  # that floor is out of sight
    assert len(looks(watch, carton(1.6, 0.3), times=2)) == 1


def test_a_person_is_not_a_fallen_thing():
    watch = core.Floor()
    looks(watch, floor())
    assert looks(watch, carton(1.6, 0.3), people=np.array([[1.7, 0.3]])) == []


def test_after_it_was_taken_away_it_can_be_reported_again():
    watch = core.Floor()
    looks(watch, floor())
    assert len(looks(watch, carton(1.6, 0.3))) == 1
    looks(watch, floor())
    assert len(looks(watch, carton(1.6, 0.3))) == 1


def test_nearest_place():
    places = {"gate": (0.0, 0.0), "corner": (0.0, 3.0)}
    assert core.nearest_place((0.0, 2.0), places) == ("corner", 1.0)
    assert core.nearest_place((0.0, 2.0), {}) is None


def hall():
    """Floor and a wall behind it, which show how far the camera sees up and to the sides."""
    y, z = np.meshgrid(np.arange(-3.0, 3.0, 0.03), np.arange(0.1, 2.0, 0.05))
    return np.vstack([floor(), np.column_stack([np.full(y.size, 3.5), y.ravel(), z.ravel()])])


def block(x, y, half, top, bottom=0.07):
    a, b = np.meshgrid(np.arange(-half, half, 0.02), np.arange(bottom, top, 0.02))
    return np.column_stack([np.full(a.size, x), y + a.ravel(), b.ravel()])


def test_a_vehicle_or_a_person_the_tracker_has_missed_is_too_tall():
    watch = core.Floor()
    looks(watch, hall())
    assert looks(watch, hall(), block(1.6, 0.3, 0.2, 1.2), times=12) == []


def test_legs_right_before_the_camera_may_go_on_above_the_image():
    watch = core.Floor()
    looks(watch, hall())
    top = CAMERA[2] + 0.6 * (2.0 - CAMERA[2]) / 3.5  # as far up as the camera sees at 0.6 m
    assert looks(watch, hall(), block(0.6, 0.0, 0.2, top), times=12) == []


def test_a_thing_at_the_side_of_the_image_may_go_on_outside_it():
    watch = core.Floor()

    def in_view(points):
        return points[np.abs(points[:, 1]) < 0.4 * points[:, 0]]

    left = np.array([0.0, 0.4, 0.0])  # from there all of it was in view
    for _ in range(6):
        watch.look(in_view(floor()) + left, CAMERA + left)
    long = block(1.5, 0.6, 0.3, 0.3)
    assert looks(watch, in_view(hall()), in_view(long), times=12) == []


def test_a_thin_sign_that_seems_to_have_moved_a_little_is_not_news():
    watch = core.Floor()
    ground = floor()
    sign = block(1.62, 0.0, 0.2, 0.76)
    looks(watch, hall(), sign)
    # A pose error of 8 cm shows floor where the sign was, and the other way round.
    for shift in (0.08, -0.08, 0.08, 0.0):
        there = sign + (shift, 0, 0)
        cell = np.floor(there[0, 0] / core.CELL)
        rest = ground[np.floor(ground[:, 0] / core.CELL) != cell]
        assert looks(watch, rest, hall()[len(ground) :], there, times=8) == []
