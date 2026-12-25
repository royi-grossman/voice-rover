import math

import numpy as np

from rover_nightwatch import core

# Optical axes (x right, y down, z ahead) seen from the map, for a camera looking along x.
AHEAD = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def wall(x=3.0):
    y, z = np.meshgrid(np.arange(-1.5, 1.5, 0.02), np.arange(0.0, 1.2, 0.02))
    return np.column_stack([np.full(y.size, x), y.ravel(), z.ravel()])


def box(x, y):
    a, b = np.meshgrid(np.arange(-0.15, 0.15, 0.015), np.arange(0.08, 0.38, 0.015))
    return np.column_stack([np.full(a.size, x), y + a.ravel(), b.ravel()])


def view(*things, x=0.0, heading=0.0):
    image = np.zeros((400, 640, 3), np.uint8)
    return core.View(
        image, np.vstack(things), AHEAD, np.array([x, 0.0, 0.3]), (300, 300, 320, 200), heading
    )


def test_nothing_changes_between_two_looks_at_a_wall():
    assert core.appeared(view(wall()), view(wall(3.02), x=0.05)) == []


def test_a_box_that_appears_is_found_where_it_stands():
    before, after = view(wall()), view(wall(), box(1.8, 0.4))
    [change] = core.appeared(before, after)
    assert math.dist(change.position, (1.8, 0.4)) < 0.1
    x, _, width, _ = change.box
    assert x + width < 320  # left of the middle: the box is to the robot's left
    assert change.box[3] > 40  # the whole box, 0.3 m at 1.8 m, down to its foot
    assert core.appeared(after, before) == []  # nothing has gone


def test_a_box_that_has_gone_is_found_the_other_way_round():
    before, after = view(wall(), box(1.8, -0.4)), view(wall())
    assert core.appeared(before, after) == []
    assert len(core.appeared(after, before)) == 1


def test_a_sliver_at_an_edge_is_not_a_change():
    sliver = box(1.8, 0.0)
    sliver = sliver[sliver[:, 1] < -0.13]
    assert core.appeared(view(wall()), view(wall(), sliver)) == []


def test_a_person_is_not_a_change():
    after = view(wall(), box(1.8, 0.4))
    assert core.appeared(view(wall()), after, np.array([[1.9, 0.4]])) == []


def test_without_an_earlier_look_behind_it_nothing_is_claimed():
    assert core.appeared(view(box(1.8, 1.0)), view(box(1.8, -0.4))) == []


def test_views_from_too_far_apart_are_not_compared():
    assert core.comparable(view(wall()), view(wall(), x=0.2, heading=0.2))
    assert not core.comparable(view(wall()), view(wall(), x=1.0))
    assert not core.comparable(view(wall()), view(wall(), heading=1.0))


def test_the_comparison_shows_both_visits():
    picture = core.comparison(view(wall()), view(wall()), [], [])
    assert picture.shape == (400, 1286, 3)


def test_arrivals():
    arrivals = core.Arrivals(navigating=1, succeeded=4)
    places = {"area A": (0.0, 0.0), "area B": (5.0, 0.0)}
    assert arrivals.on_status(1, "area A", (3.0, 0.0), places) is None
    assert arrivals.on_status(1, "area A", (0.1, 0.0), places) is None
    assert arrivals.on_status(1, "area B", (0.1, 0.0), places) == "area A"
    assert arrivals.on_status(4, "area B", (4.8, 0.0), places) == "area B"
    # Stopped on the way, and a new goal while still far off: neither is an arrival.
    assert arrivals.on_status(1, "area A", (4.8, 0.0), places) is None
    assert arrivals.on_status(0, "", (0.1, 0.0), places) is None
    assert arrivals.on_status(1, "area A", (3.0, 0.0), places) is None
    assert arrivals.on_status(1, "area B", (3.0, 0.0), places) is None
