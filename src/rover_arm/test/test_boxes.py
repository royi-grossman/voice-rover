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


SIZE = (1024, 640)


DOWN = math.radians(40)


def camera(height=1.15, pitch=DOWN) -> boxes.Camera:
    """The robot's: at the origin of a frame with x ahead, y left, z up from the floor."""
    c, s = math.cos(pitch), math.sin(pitch)
    tilt = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    axes = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])
    matrix = np.array([[358.0, 0, 512], [0, 358.0, 320], [0, 0, 1]])
    return boxes.Camera(matrix, tilt @ axes, np.array([0, 0, height]))


CAMERA = camera()


def draw(picture: np.ndarray, pose, ink: str, lying=False, body=KRAFT, camera=CAMERA) -> None:
    """Adds a box to a picture of FINE times the size: its sides and the tape on them."""
    parcel, pose = replace(PARCEL, lying=lying), np.array(pose)
    facing = boxes._facing(pose, parcel, camera.translation)

    def edges(low: float, high: float) -> np.ndarray:
        """Of all four sides, in pixels: side, lower and upper edge, two ends."""
        shape = replace(parcel, band=(low, high))
        ends = np.reshape(boxes._edges(pose, shape, [True] * 4), (4, 2, 2, 3))
        return np.round(camera.project(ends) * FINE - 0.5).astype(np.int32)

    whole = edges(0.0, parcel.height)
    cv2.fillConvexPoly(picture, cv2.convexHull(whole.reshape(-1, 2)), body)
    for side, tape in enumerate(edges(*parcel.band)):
        if facing[side]:
            cv2.fillPoly(picture, [tape.reshape(4, 2)], INKS[ink])


def scene(*parcels) -> np.ndarray:
    return drawn(SIZE, CAMERA, *parcels)


def drawn(size, camera, *parcels) -> np.ndarray:
    picture = np.full((size[1] * FINE, size[0] * FINE, 3), WALL, np.uint8)
    for parcel in parcels:
        draw(picture, *parcel, camera=camera)
    return cv2.resize(picture, size, interpolation=cv2.INTER_AREA)


def find(picture, points=None) -> dict[str, list[boxes.Found]]:
    found = boxes.find(picture, HUES.values(), [PARCEL] * len(HUES), CAMERA, SURFACES, points)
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


def test_larger_blue_things_further_back_do_not_hide_a_box():
    """Bins and trousers in the hall behind it: the tape was only the seventh largest patch."""
    pose = (0.85, 0.0, 0.0, 0.1)
    picture = scene((pose, "blue"))
    for left in range(20, 420, 50):
        cv2.rectangle(picture, (left, 40), (left + 34, 70), INKS["blue"], -1)
    (found,) = find(picture)["blue"]
    assert_there(found.box, pose)


def test_what_is_far_away_is_left_alone():
    assert find(scene(((2.3, 0.0, 0.0, 0.1), "red")))["red"]
    assert not find(scene(((2.7, 0.0, 0.0, 0.1), "red")))["red"]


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
    pose = (0.9, 0.1, height, 0.3)
    assert not find(scene((pose, "red")), seen_by_depth(pose))["red"]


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
    assert not find(picture, eye + (points - eye) * 0.9)["red"]
    assert not find(picture, eye + (points - eye) * 1.3)["red"]


@pytest.mark.parametrize("corner", [(0, 0), (300, 0), (0, 200)])
def test_a_large_red_thing_right_in_front_of_the_camera_does_no_harm(corner):
    picture = np.full((500, 800, 3), WALL, np.uint8)
    cv2.rectangle(picture, corner, (799, 499), INKS["red"], -1)
    assert not find(picture)["red"]


def seen_by_depth(pose, parcel=PARCEL) -> np.ndarray:
    """Points on the sides that face the camera, as a depth camera sees them."""
    a, b, up = parcel.axes(pose[3])
    points = []
    for side, along in ((a, b), (-a, b), (b, a), (-b, a)):
        if (CAMERA.translation - np.array(pose[:3])) @ side > parcel.side / 2:
            for u in np.linspace(-0.04, 0.04, 9):
                points += [np.array(pose[:3]) + side * 0.045 + u * along + z * up
                           for z in np.linspace(0.015, 0.11, 10)]  # fmt: skip
    return np.array(points)


def test_depth_corrects_the_distance_of_a_lying_box():
    """A standing one is measured better by what it stands on."""
    true = np.array((0.9, 0.1, 0.045, 0.3))
    seen = CAMERA.translation + (true[:3] - CAMERA.translation) * 1.04
    lying = replace(PARCEL, lying=True)
    points = seen_by_depth(true, lying)
    floor = np.array([(0.8, y, 0.001) for y in np.linspace(0, 0.2, 50)])
    guess = boxes.Found(vision.Upright(*seen, 0.3), True, 0.1, 1.0)
    box = boxes.with_depth(guess, PARCEL, CAMERA.translation, np.vstack((points, floor))).box
    assert (box.x, box.y, box.z) == pytest.approx(true[:3], abs=0.004)
    standing = boxes.Found(vision.Upright(0.91, 0.1, 0.0, 0.3), False, 0.1, 1.0)
    points = seen_by_depth((0.9, 0.1, 0.0, 0.3))
    assert boxes.with_depth(standing, PARCEL, CAMERA.translation, points) == standing


def test_without_depth_on_the_box_nothing_changes():
    guess = boxes.Found(vision.Upright(0.5, 0.0, 0.425, 0.0), False, 0.1, 1.0)
    wall = np.array([(1.5, y, z) for y in np.linspace(-1, 1, 30) for z in np.linspace(0, 1, 30)])
    for points in (np.empty((0, 3)), wall):
        assert boxes.with_depth(guess, PARCEL, CAMERA.translation, points) == guess


def above(x: float, y: float, yaw: float) -> boxes.Camera:
    """The camera at the wrist with the hand 0.12 m above a grasp at (x, y) on the table."""
    c, s, tilt = math.cos(yaw), math.sin(yaw), math.radians(20)
    turn = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    look = np.array([math.sin(tilt), 0, -math.cos(tilt)])  # down and away from the robot
    right = np.array([0, -1.0, 0])
    axes = np.column_stack((right, np.cross(look, right), look))
    place = np.array([x, y, 0.425 + 0.198 + 0.08 - 0.012]) + turn @ (-0.066, 0, 0)
    matrix = np.array([[380.0, 0, 320], [0, 380.0, 200], [0, 0, 1]])
    return boxes.Camera(matrix, turn @ axes, place)


@pytest.mark.parametrize("ink", HUES)
@pytest.mark.parametrize(
    "off", [(0, 0, 0), (0.012, -0.02, 6), (-0.012, 0.02, -8), (0.01, 0.015, 3)]
)
def test_the_camera_at_the_wrist_puts_the_first_look_right(ink, off):
    thought = vision.Upright(0.7, 0.1, 0.425, 0.3)
    true = (0.7 + off[0], 0.1 + off[1], 0.425, 0.3 + math.radians(off[2]))
    camera = above(0.7, 0.1, 0.3)
    picture = drawn((640, 400), camera, (true, ink))
    box = boxes.closer(picture, HUES[ink], PARCEL, camera, thought)
    assert (box.x, box.y) == pytest.approx(true[:2], abs=0.002)
    assert abs(math.degrees(box.yaw - true[3])) < 1.5


def test_a_box_that_is_gone_is_not_seen_from_the_wrist():
    camera, thought = above(0.7, 0.1, 0.0), vision.Upright(0.7, 0.1, 0.425, 0.0)
    for parcels in ((), (((0.7, 0.1, 0.425, 0.0), "blue"),)):
        picture = drawn((640, 400), camera, *parcels)
        assert boxes.closer(picture, HUES["red"], PARCEL, camera, thought) is None


@pytest.mark.parametrize("inks", [["red"] * 4, ["red", "blue", "green", "red"]])
@pytest.mark.parametrize("off", [(0, 0, 0), (0.02, -0.015, 0.015), (-0.018, 0.02, -0.02)])
def test_a_pile_is_measured_though_the_tapes_of_neighbours_run_into_one(inks, off):
    """Seen across a corner no gap shows between neighbours, and with one colour none is found."""
    x, y, turn = pile = 0.85, -0.1, math.radians(40)
    c, s = math.cos(turn), math.sin(turn)
    spots = [(0.049, 0.049), (0.049, -0.049), (-0.049, 0.049), (-0.049, -0.049)]
    where = [(x + c * a - s * b, y + s * a + c * b, 0.0, turn) for a, b in spots]
    order = sorted(range(4), key=lambda i: -math.hypot(*where[i][:2]))
    view = scene(*((where[i], inks[i]) for i in order))
    hues = tuple(HUES.values())
    standing = [(hues, PARCEL, (*spot, 0.0)) for spot in spots]
    thought = tuple(a + b for a, b in zip(pile, off, strict=True))
    found = boxes.straighten(view, standing, CAMERA, thought, (0.0, 0.0))
    assert found[:2] == pytest.approx(pile[:2], abs=0.003)
    assert math.degrees(found[2] - turn) == pytest.approx(0, abs=0.5)
    # With the direction known, and 0.2 degrees wrong, only the place is looked for.
    known = (*thought[:2], turn + math.radians(0.2))
    found = boxes.straighten(view, standing, CAMERA, known, (0.0, 0.0), turned=False)
    assert found[:2] == pytest.approx(pile[:2], abs=0.003)
    assert found[2] == pytest.approx(known[2])


@pytest.mark.parametrize("dx", [-0.01, 0.0, 0.01])
@pytest.mark.parametrize("dy", [-0.012, -0.008, 0.008, 0.012])
def test_a_long_row_is_not_taken_for_one_a_gap_further_along(dx, dy):
    """There the tapes of the neighbours fit nearly as well. It put a box down on the next one."""
    x, y, turn = pile = 0.8, 0.0, 0.05
    c, s = math.cos(turn), math.sin(turn)
    spots = [(a, 0.098 * i) for a in (0.049, -0.049) for i in range(-2, 3)]
    where = [(x + c * a - s * b, y + s * a + c * b, 0.0, turn) for a, b in spots]
    inks = ["red", "blue", "red", "green", "red"] * 2
    view = scene(*zip(where, inks, strict=True))
    standing = [(tuple(HUES.values()), PARCEL, (*spot, 0.0)) for spot in spots]
    thought = (x + dx, y + dy, turn)
    found = boxes.straighten(view, standing, CAMERA, thought, (0.0, 0.0), turned=False)
    assert found[:2] == pytest.approx(pile[:2], abs=0.003)


def block(pile):
    """Four rows of three stacks, two boxes high, and the first row nearest to the camera missing
    the upper box on the left. The order in which to draw them, and what stands where."""
    x, y, turn = pile
    c, s = math.cos(turn), math.sin(turn)
    spots = [(0.098 * i, 0.098 * j, 0.12 * k) for k in range(2) for i in range(4) for j in range(3)]
    spots.remove((0.0, 0.196, 0.12))
    spots.sort(key=lambda p: (p[2], -p[0], -abs(p[1] - 0.098)))
    inks = [list(HUES)[(3 * i + i // 5) % 3] for i in range(len(spots))]
    where = [(x + c * a - s * b, y + s * a + c * b, z, turn) for a, b, z in spots]
    view = scene(*zip(where, inks, strict=True))
    return view, [(tuple(HUES.values()), PARCEL, spot) for spot in spots]


def test_boxes_in_front_hide_tapes_though_their_own_do_not_count():
    """Only the nearest tapes are looked for. It did not know that others stood before those, missed
    what they hid, and gave up in plain view of a large pile."""
    pile = 0.7, -0.1, 0.05
    view, boxes_there = block(pile)
    around = 0.196, 0.196
    boxes_there.sort(key=lambda box: math.dist(box[2][:2], around))
    near, rest = boxes_there[:9], [box[1:] for box in boxes_there[9:]]
    assert boxes.straighten(view, near, CAMERA, pile, around, turned=False) is None
    found = boxes.straighten(view, near, CAMERA, pile, around, turned=False, hiding=rest)
    assert found[:2] == pytest.approx(pile[:2], abs=0.003)


@pytest.mark.parametrize("way", [(1, 0), (-1, 0), (0, 1), (0, -1)])
def test_a_place_that_is_a_slot_off_is_refused_and_one_a_few_centimetres_off_is_put_right(way):
    pile = 0.7, -0.1, 0.05
    view, standing = block(pile)
    for off in (0.01, 0.03):
        thought = pile[0] + off * way[0], pile[1] + off * way[1], pile[2]
        found = boxes.straighten(view, standing, CAMERA, thought, (0.0, 0.098), turned=False)
        assert found[:2] == pytest.approx(pile[:2], abs=0.003)
    for off in (0.049, 0.098):
        thought = pile[0] + off * way[0], pile[1] + off * way[1], pile[2]
        assert boxes.straighten(view, standing, CAMERA, thought, (0.0, 0.098), turned=False) is None


def test_an_empty_floor_is_no_pile():
    standing = [((HUES["red"],), PARCEL, (0.0, 0.0, 0.0))]
    assert boxes.straighten(scene(), standing, CAMERA, (0.85, 0.0, 0.0), (0.0, 0.0)) is None
