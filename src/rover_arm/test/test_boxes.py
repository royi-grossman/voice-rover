"""Boxes are found by their tape in pictures drawn here, without ROS or a simulator."""

import math
from dataclasses import replace

import cv2
import numpy as np
import pytest

from rover_arm import boxes, vision

PARCEL = boxes.Parcel(0.09, 0.12, (0.078, 0.104))
HUES = {"red": 2.0, "blue": 226.0, "green": 132.0}
INKS = {"red": (100, 22, 20), "blue": (21, 38, 95), "green": (22, 66, 31)}
KRAFT, WALL = (88, 66, 43), (106, 106, 104)
SURFACES = (0.0, 0.425)
FINE = 8  # each pixel is drawn as 8 x 8


def camera(height=0.205, pitch=0.08) -> boxes.Camera:
    """The robot's: at the origin of a frame with x ahead, y left, z up from the floor."""
    c, s = math.cos(pitch), math.sin(pitch)
    tilt = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    axes = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])
    matrix = np.array([[280.0, 0, 400], [0, 280.0, 250], [0, 0, 1]])
    return boxes.Camera(matrix, tilt @ axes, np.array([0, 0, height]))


CAMERA = camera()


def draw(picture: np.ndarray, pose, ink: str, lying=False, body=KRAFT) -> None:
    """Adds a box to a picture of FINE times the size: its sides and the tape on them."""
    parcel, pose = replace(PARCEL, lying=lying), np.array(pose)
    facing = boxes._facing(pose, parcel, CAMERA.translation)

    def edges(low: float, high: float) -> np.ndarray:
        """Of all four sides, in pixels: side, lower and upper edge, two ends."""
        shape = replace(parcel, band=(low, high))
        ends = np.reshape(boxes._edges(pose, shape, [True] * 4), (4, 2, 2, 3))
        return np.round(CAMERA.project(ends) * FINE - 0.5).astype(np.int32)

    whole = edges(0.0, parcel.height)
    cv2.fillConvexPoly(picture, cv2.convexHull(whole.reshape(-1, 2)), body)
    for side, tape in enumerate(edges(*parcel.band)):
        if facing[side]:
            cv2.fillPoly(picture, [tape.reshape(4, 2)], INKS[ink])


def scene(*parcels) -> np.ndarray:
    picture = np.full((500 * FINE, 800 * FINE, 3), WALL, np.uint8)
    for parcel in parcels:
        draw(picture, *parcel)
    return cv2.resize(picture, (800, 500), interpolation=cv2.INTER_AREA)


def find(picture, points=None) -> dict[str, list[boxes.Found]]:
    found = boxes.find(picture, HUES.values(), PARCEL, CAMERA, SURFACES, points)
    return dict(zip(HUES, found, strict=True))


def assert_there(box: vision.Upright, pose, near=0.015) -> None:
    assert (box.x, box.y, box.z) == pytest.approx(pose[:3], abs=near)
    assert abs(math.degrees(math.remainder(box.yaw - pose[3], math.pi / 2))) < 3


@pytest.mark.parametrize("ink", HUES)
@pytest.mark.parametrize("degrees", [0, 20, 45, 70])
@pytest.mark.parametrize("place", [(0.55, 0.0, 0.425), (0.65, -0.29, 0.425), (0.55, 0.1, 0.0)])
def test_a_box_is_found_on_the_table_and_on_the_floor(ink, degrees, place):
    pose = (*place, math.radians(degrees))
    found = find(scene((pose, ink)))
    assert [len(found[i]) for i in HUES] == [i == ink for i in HUES]
    assert not found[ink][0].lying
    assert_there(found[ink][0].box, pose)


def test_neighbours_are_told_apart():
    poses = {"red": (0.6, 0.125, 0.425, 0.2), "blue": (0.6, 0.0, 0.425, 0.7),
             "green": (0.6, -0.125, 0.425, -0.3)}  # fmt: skip
    found = find(scene(*((pose, ink) for ink, pose in poses.items())))
    for ink, pose in poses.items():
        assert_there(found[ink][0].box, pose)


@pytest.mark.parametrize("degrees", [90, 30, 110, 135, -45, -70, -120])
def test_a_box_on_its_side_is_not_taken_for_a_standing_one(degrees):
    pose = (0.65, 0.05, 0.045, math.pi + math.radians(degrees))
    (found,) = find(scene((pose, "red", True)))["red"]
    assert found.lying


@pytest.mark.parametrize("degrees", range(0, 360, 20))
def test_a_box_on_its_side_never_looks_like_a_standing_one(degrees):
    """Seen on its lid or underside it shows no tape and is not recognised at all."""
    pose = (0.75, 0.0, 0.045, math.radians(degrees))
    assert all(f.lying for f in find(scene((pose, "blue", True)))["blue"])


@pytest.mark.parametrize(
    "corners", [((300, 100), (330, 400)), ((100, 60), (500, 220)), ((390, 90), (410, 110))]
)
def test_other_red_things_are_not_boxes(corners):
    """A post, a panel, a small sign."""
    picture = np.full((500, 800, 3), WALL, np.uint8)
    cv2.rectangle(picture, *corners, INKS["red"], -1)
    assert not find(picture)["red"]


@pytest.mark.parametrize("height", [0.12, 0.24, 0.31, 0.6])
def test_cardboard_with_a_red_strip_on_a_pallet_or_a_shelf_is_not_ours(height):
    """In the detailed hall the racks are full of them. One was taken for the box that was lost."""
    assert not find(scene(((0.9, 0.1, height, 0.3), "red")))["red"]


def test_a_strip_of_the_right_size_that_is_not_on_cardboard_is_not_a_box():
    pose = (0.6, 0.0, 0.0, 0.3)
    assert find(scene((pose, "blue")))["blue"]
    for body in (WALL, (60, 70, 90), INKS["green"]):
        assert not find(scene((pose, "blue", False, body)))["blue"]


def test_the_depth_picture_has_a_veto():
    """Something as far away as the box seems to be, or a larger one much further away."""
    pose = (0.8, 0.1, 0.0, 0.3)
    picture, points = scene((pose, "red")), seen_by_depth(pose)
    assert find(picture, points)["red"]
    eye = CAMERA.translation
    assert not find(picture, eye + (points - eye) * 1.3)["red"]


@pytest.mark.parametrize("corner", [(0, 0), (300, 0), (0, 200)])
def test_a_large_red_thing_right_in_front_of_the_camera_does_no_harm(corner):
    picture = np.full((500, 800, 3), WALL, np.uint8)
    cv2.rectangle(picture, corner, (799, 499), INKS["red"], -1)
    assert not find(picture)["red"]


def seen_by_depth(pose) -> np.ndarray:
    """Points on the sides that face the camera, as a depth camera sees them."""
    a, b, _ = PARCEL.axes(pose[3])
    points = []
    for side, along in ((a, b), (-a, b), (b, a), (-b, a)):
        if (CAMERA.translation - np.array(pose[:3])) @ side > PARCEL.side / 2:
            for u in np.linspace(-0.04, 0.04, 9):
                points += [np.array(pose[:3]) + side * 0.045 + u * along + (0, 0, z)
                           for z in np.linspace(0.015, 0.11, 10)]  # fmt: skip
    return np.array(points)


def test_depth_corrects_the_distance():
    true = np.array((0.9, 0.1, 0.425, 0.3))
    seen = CAMERA.translation + (true[:3] - CAMERA.translation) * 1.04
    guess = boxes.Found(vision.Upright(*seen, 0.3), False, 0.1, 1.0)
    table = np.array([(0.8, y, 0.424) for y in np.linspace(0, 0.2, 50)])
    points = np.vstack((seen_by_depth(true), table))
    box = boxes.with_depth(guess, PARCEL, CAMERA.translation, points).box
    assert (box.x, box.y, box.z) == pytest.approx(true[:3], abs=0.002)


def test_without_depth_on_the_box_nothing_changes():
    guess = boxes.Found(vision.Upright(0.5, 0.0, 0.425, 0.0), False, 0.1, 1.0)
    wall = np.array([(1.5, y, z) for y in np.linspace(-1, 1, 30) for z in np.linspace(0, 1, 30)])
    for points in (np.empty((0, 3)), wall):
        assert boxes.with_depth(guess, PARCEL, CAMERA.translation, points) == guess
