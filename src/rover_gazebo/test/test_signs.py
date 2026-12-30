"""Where the signs of the areas hang: can the robot read them, and is the floor before them free?"""

import math
import re
from pathlib import Path

import numpy as np
import pytest
import yaml

from rover_gazebo import layout as layout_lib
from rover_gazebo import world_gen

SRC = Path(__file__).parents[2]
LAYOUTS = {
    name: layout_lib.load(SRC / f"rover_gazebo/config/{name}.yaml")
    for name in ("warehouse", "warehouse_large")
}
SENSORS = (SRC / "rover_description/urdf/sensors.xacro").read_text()
VIEWS = yaml.safe_load((SRC / "rover_sensors/config/sensors.yaml").read_text())
VIEWS = VIEWS["/**/camera_head"]["ros__parameters"]["views"]
PLACES = yaml.safe_load((SRC / "rover_places/config/places.yaml").read_text())
PLACES = PLACES["places"]["ros__parameters"]
AHEAD = PLACES["pile_ahead"]
BUILDS = 0.62  # m from the middle of the robot to a box it puts down
# Depth, width and height. The third is what is planned: 9 x 9 boxes of 9 cm in four layers.
PILES = [(0.29, 0.29, 0.48), (0.32, 0.42, 0.64), (0.88, 0.88, 0.48)]


def number(name: str) -> float:
    return float(re.search(rf'name="{name}" value="(-?[\d.]+)"', SENSORS).group(1))


WIDTH, HEIGHT = (
    int(re.search(rf"<{side}>(\d+)<", SENSORS).group(1)) for side in ("width", "height")
)
FOCAL = WIDTH / 2 / math.tan(float(re.search(r"horizontal_fov>([\d.]+)<", SENSORS).group(1)) / 2)
CAMERA = number("head_x"), number("mast_y"), number("head_height")


def unread(x: float, y: float, yaw: float, tilt: float, pile=None) -> str:
    """Why a robot at (x, y) cannot read the tag, "" if it can. The sign is on a wall at x = AHEAD,
    the pile in the middle of its square, at the origin."""
    c, s = math.cos(yaw), math.sin(yaw)
    camera = np.array(
        [x + c * CAMERA[0] - s * CAMERA[1], y + s * CAMERA[0] + c * CAMERA[1], CAMERA[2]]
    )
    forward = np.array([c * math.cos(tilt), s * math.cos(tilt), -math.sin(tilt)])
    right = np.array([s, -c, 0.0])
    down = np.cross(forward, right)
    half = world_gen.TAG_SIZE / 2
    low = layout_lib.ON_WALL + (layout_lib.PLATE[1] - world_gen.TAG_SIZE) / 2
    corners = [(AHEAD, a, low + b) for a in (-half, half) for b in (0, 2 * half)]
    rays = np.array(corners) - camera
    middle = rays.mean(0)
    if math.acos(middle[0] / np.linalg.norm(middle)) > PLACES["max_view_angle"]:
        return "from the side"
    depth = rays @ forward
    if (depth < 0.05).any():
        return "out of the picture"
    u, v = FOCAL * (rays @ right) / depth, FOCAL * (rays @ down) / depth
    if max(abs(u)) > WIDTH / 2 - 8 or max(abs(v)) > HEIGHT / 2 - 8:
        return "out of the picture"
    if pile:
        size = np.array(pile)
        points = camera + np.linspace(0, 1, 100)[:, None, None] * rays
        at = points - np.array([0, 0, size[2] / 2])
        if (abs(at) < size / 2).all(-1).any():
            return "hidden by the pile"
    return ""


@pytest.mark.parametrize("pile", PILES)
@pytest.mark.parametrize("view", ["driving", "down"])
def test_the_sign_is_read_over_a_full_pile_where_the_arm_takes_over(pile, view):
    """Up to 0.5 m before the place it was to stand at, which may be 45 degrees off the axis. The
    robot turns to the point between the square and the sign."""
    tried, failed = 0, []
    for off in np.radians(range(-45, 46, 15)):
        for left in (0.0, 0.25, 0.5):
            for way in np.radians(range(0, 360, 30)):
                x = AHEAD - 1.2 * math.cos(off) + left * math.cos(way)
                y = 1.2 * math.sin(off) + left * math.sin(way)
                if math.hypot(x, y) < BUILDS or AHEAD - x < 0.45:
                    continue  # it does not stand in the pile or the wall
                yaw = math.atan2(-y, AHEAD / 2 - x)
                tried += 1
                if why := unread(x, y, yaw, VIEWS[view], pile):
                    failed.append((why, round(x, 2), round(y, 2)))
    assert tried > 100
    # Only from almost beside the wall it is not. From there the robot drives on first.
    assert all(why == "from the side" for why, *_ in failed) and len(failed) < 0.03 * tried, failed


@pytest.mark.parametrize("pile", PILES)
def test_the_sign_is_read_over_a_full_pile_where_the_robot_puts_boxes_down(pile):
    failed = []
    for x in (-pile[0] / 2 + 0.05, 0.0, pile[0] / 2 - 0.05):
        for y in (-pile[1] / 2 + 0.05, 0.0, pile[1] / 2 - 0.05):
            if x > -pile[0] / 2 + 0.1 and pile[0] > 0.5:
                continue  # before a deep pile it stands at its near side
            if why := unread(x - BUILDS, y, 0.0, VIEWS["down"], pile):
                failed.append((why, x, y))
    assert not failed


@pytest.mark.parametrize("pile", PILES)
def test_the_sign_is_read_from_the_aisle(pile):
    for far in np.arange(1.0, 5.5, 0.25):
        for off in np.radians(range(-50, 51, 10)):
            x, y = AHEAD - far * math.cos(off), far * math.sin(off)
            if math.hypot(x, y) > pile[0]:
                assert not unread(x, y, math.atan2(-y, AHEAD - x), VIEWS["driving"], pile)


def test_a_sign_as_low_as_they_were_would_be_hidden(monkeypatch):
    monkeypatch.setattr(layout_lib, "ON_WALL", 0.24)
    assert unread(-BUILDS - 0.44, 0.0, 0.0, VIEWS["driving"], PILES[2]) == "hidden by the pile"


def areas(name: str) -> list[dict]:
    return [s for s in LAYOUTS[name]["signs"] if not s.get("two_sided")]


@pytest.mark.parametrize("name", LAYOUTS)
def test_the_signs_of_the_areas_lie_flat_on_something_and_look_away_from_it(name):
    layout = LAYOUTS[name]
    solid = [b for key in ("walls", "racks", "props") for b in layout_lib.boxes(layout, key)]
    half = [size / 2 for size in layout["size"]]
    assert len(areas(name)) == len(layout["signs"]) - 1
    for sign in areas(name):
        x, y, yaw = sign["pose"]
        for along in (-0.1, 0.1):
            back = x - along * math.sin(yaw) - 0.03 * math.cos(yaw)
            side = y + along * math.cos(yaw) - 0.03 * math.sin(yaw)
            outside = abs(back) > half[0] or abs(side) > half[1]
            assert outside or min(b.distance(back, side) for b in solid) == 0.0, sign["label"]
        assert min(b.distance(x, y) for b in solid) > 0.0 or name == "warehouse", sign["label"]


@pytest.mark.parametrize("name", LAYOUTS)
def test_the_square_before_every_sign_is_free_and_so_is_the_robot_before_it(name):
    layout = LAYOUTS[name]
    things = [
        b
        for key in ("walls", "racks", "props", "low_obstacles")
        for b in layout_lib.boxes(layout, key)
    ] + layout_lib.stations(layout)
    movers = layout["people"] + layout.get("vehicles", [])
    for sign in areas(name):
        x, y, yaw = sign["pose"]

        def spot(ahead, left, x=x, y=y, yaw=yaw):
            c, s = math.cos(yaw), math.sin(yaw)
            return x + ahead * c - left * s, y + ahead * s + left * c

        for ahead in np.arange(0.1, 1.06, 0.1):
            for left in np.arange(-0.5, 0.51, 0.1):
                assert min(b.distance(*spot(ahead, left)) for b in things) > 0.0, sign["label"]
        robot = spot(AHEAD + BUILDS, 0.0)
        assert min(b.distance(*robot) for b in things) > 0.5, sign["label"]
        for mover in movers:
            for (x0, y0), (x1, y1) in zip(mover["route"], mover["route"][1:], strict=False):
                way = [(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t) for t in np.linspace(0, 1, 50)]
                assert min(math.dist(robot, p) for p in way) > 1.0, (sign["label"], mover["name"])


def test_there_is_room_for_more_squares_along_the_walls():
    """In the small hall three of 1 m side by side, with the robot before each."""
    layout = LAYOUTS["warehouse"]
    things = [
        b for key in ("racks", "props", "low_obstacles") for b in layout_lib.boxes(layout, key)
    ]
    things += layout_lib.stations(layout)
    for sign in areas("warehouse"):
        x, y, yaw = sign["pose"]
        lengths = {-1: 0, 1: 0}
        for side in lengths:
            for left in np.arange(0.0, 6.0, 0.1):
                spots = [
                    (x + a * math.cos(yaw) - side * left * math.sin(yaw),
                     y + a * math.sin(yaw) + side * left * math.cos(yaw))
                    for a in (0.1, 0.55, 1.05)
                ]  # fmt: skip
                if min(b.distance(*p) for b in things for p in spots) <= 0.0:
                    break
                lengths[side] = left
        assert sum(lengths.values()) > 3.0, (sign["label"], lengths)
