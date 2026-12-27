"""The visible people walk: feet that hold the floor, limbs that stay together, rest when still."""

import math

import numpy as np
import pytest

from rover_gazebo import gait

RATE = 30


def journey(speed=0.7):
    """Stand, walk, stand, turn round, walk back: (t, x, y, yaw) as the people driver makes them."""
    x = yaw = 0.0
    for i in range(int(12 * RATE)):
        t = i / RATE
        yield t, x, 0.0, yaw
        if 1 <= t < 5 or 8 <= t < 11:
            x += speed / RATE * math.cos(yaw)
        elif 6 <= t < 6 + math.pi / 2.5:
            yaw = min(math.pi, yaw + 2.5 / RATE)


def walk(speed=0.7):
    figure = gait.Figure("p")
    for t, x, y, yaw in journey(speed):
        yield figure, t, x, figure.update(t, x, y, yaw)


def sole(parts, side):
    """Heel and ball of a foot in the world."""
    rotation, ankle = parts[f"{side}_foot"]
    return [
        ankle + rotation @ np.array([along, 0.0, -gait.ANKLE[2]])
        for along in (gait.HEEL, gait.BALL)
    ]


@pytest.mark.parametrize("speed", [0.4, 0.6, 0.7, 1.0])
def test_a_foot_on_the_floor_does_not_slide(speed):
    before = {}
    planted = 0
    for figure, _, _, parts in walk(speed):
        for side, foot in figure.feet.items():
            points = sole(parts, side) if foot.swing is None else None
            if points and before.get(side):
                # Rolling, the foot turns about its heel or its ball: that point holds.
                slip = min(np.linalg.norm(a - b) for a, b in zip(points, before[side], strict=True))
                assert slip < 0.002
                planted += 1
            before[side] = points
    assert planted > 200


def test_one_foot_is_always_on_the_floor_and_none_below_it():
    for figure, _, _, parts in walk():
        assert any(foot.swing is None for foot in figure.feet.values())
        assert min(point[2] for side in gait.SIDES for point in sole(parts, side)) > -0.002


def test_legs_and_arms_move_and_stay_attached():
    swings = {"left": [], "right": []}
    for _, _, _, parts in walk():
        for side, sign in gait.SIDES.items():
            for upper, lower, joint, end in (
                ("thigh", "shin", gait.HIP, gait.KNEE),
                ("shin", "foot", gait.KNEE, gait.ANKLE),
                ("upper_arm", "forearm", gait.SHOULDER, gait.ELBOW),
            ):
                rotation, start = parts[f"{side}_{upper}"]
                offset = gait.side_of(end, sign) - gait.side_of(joint, sign)
                gap = start + rotation @ offset - parts[f"{side}_{lower}"][1]
                assert np.linalg.norm(gap) < 0.005
            swings[side].append(parts[f"{side}_foot"][1] - parts["torso"][1])
    for steps in swings.values():
        ahead = [step[0] for step in steps]
        assert max(ahead) - min(ahead) > 0.4


@pytest.mark.parametrize("speed", [0.6, 0.7])
def test_the_rhythm_follows_the_speed(speed):
    figure, landings, was = gait.Figure("p"), 0, None
    for i in range(20 * RATE):
        figure.update(i / RATE, speed * i / RATE, 0.0, 0.0)
        flying = any(foot.swing is not None for foot in figure.feet.values())
        landings += was is True and not flying
        was = flying
    assert landings == pytest.approx(20 * speed / gait.step_length(speed), abs=2)


def test_a_person_who_stops_stands_still():
    rest = gait.standing(0.0, 0.0, 0.0)
    for _, t, x, parts in walk():
        if 0 <= t < 1 or 5.99 <= t < 6.0:
            for part, (rotation, position) in rest.items():
                assert np.allclose(parts[part][1] - [x, 0, 0], position, atol=0.06)
                assert np.allclose(parts[part][0], rotation, atol=0.12), part


def test_the_visible_figure_stays_with_the_body_the_lidar_sees():
    for _, _, x, parts in walk():
        assert np.linalg.norm(parts["torso"][1][:2] - [x, 0]) < 0.03


def test_quaternions():
    for rotation in (gait.turn_z(3.0), gait.turn_y(-1.2) @ gait.turn_z(2.0), np.eye(3)):
        w, x, y, z = gait.quaternion(rotation)
        back = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
            ]
        )
        assert np.allclose(back, rotation, atol=1e-6)
