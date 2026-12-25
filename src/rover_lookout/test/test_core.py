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
