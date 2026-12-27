"""Positions from made-up range measurements."""

import numpy as np
import pytest

from rover_people.detector import Box
from rover_people.locate import DEPTH, LIDAR, SURFACE, Camera, locate, locate_all

# Looks along the map's x axis from 0.25 m above the floor, like the robot's camera.
LOOK_AHEAD = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
CAMERA = Camera(280.0, 280.0, 400.0, 250.0, LOOK_AHEAD, np.array([0.0, 0.0, 0.25]))


def surface(x, left, right, bottom, top, n=400, seed=0):
    rng = np.random.default_rng(seed)
    return np.column_stack(
        [
            np.full(n, x) + rng.normal(0, 0.01, n),
            rng.uniform(left, right, n),
            rng.uniform(bottom, top, n),
        ]
    )


def box_around(points):
    u, v, _ = CAMERA.project(points)
    return Box(u.min(), v.min(), u.max(), v.max(), 0.9)


def test_the_projection_has_the_right_signs():
    u, v, z = CAMERA.project(np.array([[2.0, 0.5, 1.0]]))
    assert z == pytest.approx(2.0)
    assert u[0] < 400 and v[0] < 250, "left and up on the map is left and up in the image"


def test_the_wall_behind_a_person_does_not_count():
    person = surface(3.0, 0.4, 0.8, 0.2, 1.6, n=250)
    wall = surface(5.0, -3.0, 3.0, 0.0, 1.5, n=4000)
    x, y = locate(box_around(person), np.vstack([wall, person]), CAMERA, DEPTH)
    assert x == pytest.approx(3.0 + SURFACE, abs=0.05)
    assert y == pytest.approx(0.6, abs=0.08)


def test_a_low_edge_in_front_does_not_count():
    person = surface(3.0, -0.2, 0.2, 0.2, 1.6, n=400)
    speck = surface(1.0, -0.05, 0.05, 0.2, 0.3, n=25)
    x, _ = locate(box_around(person), np.vstack([speck, person]), CAMERA, DEPTH)
    assert x == pytest.approx(3.0 + SURFACE, abs=0.05)


def test_the_floor_is_not_a_person():
    person = surface(3.0, -0.2, 0.2, 0.0, 1.6)
    floor = np.column_stack([np.linspace(0.5, 3, 500), np.zeros(500), np.zeros(500)])
    assert locate(box_around(person), floor, CAMERA, DEPTH) is None


def test_the_lidar_finds_the_legs():
    person = surface(6.0, -0.2, 0.2, 0.0, 1.7)
    legs = np.array([[6.0, 0.1, 0.26], [6.0, -0.1, 0.26], [7.5, 0.0, 0.26], [9.0, 2.0, 0.26]])
    x, y = locate(box_around(person), legs, CAMERA, LIDAR)
    assert (x, y) == pytest.approx((6.0 + SURFACE, 0.0), abs=0.05)


def test_too_little_to_go_by():
    person = surface(3.0, -0.2, 0.2, 0.2, 1.6)
    assert locate(box_around(person), np.empty((0, 3)), CAMERA, DEPTH) is None
    assert locate(box_around(person), person[:3], CAMERA, DEPTH) is None


def behind_somebody(left, right):
    """What the depth camera sees of a person 3.2 m away with somebody else standing at 2 m."""
    front = surface(2.0, -0.2, 0.2, 0.0, 1.6, n=900)
    back = surface(3.2, left, right, 0.0, 1.6, n=400)
    boxes = [box_around(back), box_around(front)]
    hidden = (back[:, 1] / back[:, 0] < 0.2 / 2.0) & (back[:, 1] / back[:, 0] > -0.2 / 2.0)
    points = np.vstack([front, back[~hidden]])
    return locate_all(boxes, points, np.empty((0, 3)), CAMERA)


def test_a_hidden_person_is_not_placed_where_the_one_in_front_stands():
    ((_, spot),) = behind_somebody(0.05, 0.45)
    assert spot[0] == pytest.approx(2.0 + SURFACE, abs=0.05)


def test_somebody_who_looks_out_from_behind_is_placed_behind():
    (_, front), (_, back) = behind_somebody(0.2, 0.6)
    assert front[0] == pytest.approx(2.0 + SURFACE, abs=0.05)
    assert back[0] == pytest.approx(3.2 + SURFACE, abs=0.05)


def test_a_person_who_fills_the_image_is_not_placed_at_the_wall_behind_them():
    # Beside the robot, where the narrower depth camera sees only what is behind their shoulder.
    near = surface(0.7, 0.45, 0.95, 0.0, 1.7)
    wall = surface(5.0, 1.0, 6.0, 0.05, 2.5, n=4000)
    legs = np.column_stack([np.full(20, 0.7), np.linspace(0.6, 0.8, 20), np.full(20, 0.26)])
    ((_, spot),) = locate_all([box_around(near)], wall, legs, CAMERA)
    assert spot == pytest.approx((0.76, 0.76), abs=0.05)


def from_the_mast(tilt):
    """The camera as the robot carries it, looking down along the map's x axis."""
    s, c = np.sin(tilt), np.cos(tilt)
    down = np.array([[0.0, -s, c], [-1.0, 0.0, 0.0], [0.0, -c, -s]])
    return Camera(358.0, 358.0, 512.0, 320.0, down, np.array([0.0, 0.0, 1.15]))


@pytest.mark.parametrize("tilt", [0.35, 0.7])
def test_what_ends_below_a_head_is_no_person(tilt):
    camera = from_the_mast(tilt)
    crates, person = surface(2.0, -0.2, 0.2, 0.2, 0.8), surface(2.0, 0.6, 1.0, 0.2, 1.7)
    boxes = []
    for points in (crates, person):
        u, v, _ = camera.project(points)
        boxes.append(Box(u.min(), max(v.min(), 0.0), u.max(), v.max(), 0.6))
    found = locate_all(boxes, np.vstack([crates, person]), np.empty((0, 3)), camera)
    assert [box for box, _ in found] == boxes[1:]


def test_a_person_cut_off_by_the_edge_of_the_picture_counts():
    camera = from_the_mast(0.7)
    legs = surface(1.0, -0.2, 0.2, 0.2, 0.9)
    u, v, _ = camera.project(legs)
    assert locate_all([Box(u.min(), 0.0, u.max(), v.max(), 0.6)], legs, np.empty((0, 3)), camera)
