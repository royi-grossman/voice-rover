"""How thick the arm is, with its cable and the camera at the hand: for the planning of the piles
and for the check that measures how close it came to them."""

import math

import numpy as np

from rover_arm import kinematics

CABLE = 0.005  # m, half of its thickness
UP_TO_ROLL = 0.19  # m from the elbow to where the forearm turns
# m, of the link: from and to along it, from and to across it in the plane in which the arm bends,
# half its width. As the meshes in rover_description, the cable behind the arm included.
LINKS = (
    (  # upper arm
        (-0.046, 0.05, -0.046, 0.046, 0.053),
        (0.05, 0.345, -0.0435, 0.034, 0.036),
        (0.0, 0.08, -0.062, 0.0, CABLE),
        (0.08, 0.29, -0.047, 0.0, CABLE),
        (0.29, 0.38, -0.062, 0.0, CABLE),
    ),
    (  # forearm
        (-0.04, 0.041, -0.0405, 0.0405, 0.047),
        (0.04, 0.187, -0.0405, 0.0305, 0.032),
        (0.0, 0.08, -0.055, 0.0, CABLE),
        (0.08, 0.19, -0.042, 0.0, CABLE),
    ),
    (  # the part of it that turns
        (0.0, 0.15, -0.0365, 0.0295, 0.0295),
        (0.0, 0.1, -0.036, 0.0, CABLE),
        (0.1, 0.171, -0.049, 0.0, CABLE),
    ),
    (  # wrist
        (-0.03, 0.03, -0.03, 0.03, 0.037),
        (0.03, 0.06, -0.025, 0.025, 0.029),
        (-0.003, 0.07, -0.05, 0.0, CABLE),
    ),
)
# m: along the hand, across it, above the lips. It is square, the camera is on the side that
# faces the robot.
HAND = (
    (-0.04, 0.04, 0.04, 0.0),
    (-0.082, -0.03, 0.031, 0.02),
)
SLICE = 0.02  # m


def _slices():
    """Points of every link, along it and across it, N x 2 x 2 x 2, and half the width of each."""
    links = []
    for pieces in LINKS:
        ends, wide = [], []
        for start, end, low, high, half in pieces:
            cuts = np.linspace(start, end, 1 + math.ceil((end - start) / SLICE))
            for a, b in zip(cuts, cuts[1:], strict=False):
                ends.append([[(a, low), (a, high)], [(b, low), (b, high)]])
                wide.append(half)
        links.append((np.array(ends).reshape(-1, 4, 2), np.array(wide)))
    return links


SLICES = _slices()
PARTS = "upper arm", "forearm", "forearm", "wrist"
NAMES = tuple(
    f"cable at the {part}" if half == CABLE else part
    for part, (_, wide) in zip(PARTS, SLICES, strict=True)
    for half in wide
) + ("hand", "camera")


def outline(joints) -> np.ndarray:
    """What the arm covers, seen from above, for a hand that points down. A row for each of NAMES:
    x, y, half its length, half its width, direction and height of the underside, for the robot."""
    pan, shoulder, elbow, _, wrist, tool = joints
    _, at_elbow, at_wrist, lips = kinematics.links(joints)
    share = UP_TO_ROLL / kinematics.FOREARM
    at_roll = [a + share * (b - a) for a, b in zip(at_elbow, at_wrist, strict=True)]
    base = (kinematics.BASE_X, 0.0, kinematics.SHOULDER_Z)
    c, s = math.cos(pan), math.sin(pan)
    rows = []
    turned = shoulder, shoulder + elbow, shoulder + elbow, shoulder + elbow + wrist
    for (points, wide), start, angle in zip(
        SLICES, (base, at_elbow, at_roll, at_wrist), turned, strict=True
    ):
        along, across = points[..., 0], points[..., 1]
        ahead = along * math.sin(angle) + across * math.cos(angle)
        height = start[2] + along * math.cos(angle) - across * math.sin(angle)
        near, far = ahead.min(axis=1), ahead.max(axis=1)
        middle = (near + far) / 2
        rows.append(
            np.column_stack(
                (start[0] + c * middle, start[1] + s * middle, (far - near) / 2, wide,
                 np.full(len(wide), pan), height.min(axis=1))
            )
        )  # fmt: skip
    hand = pan - tool
    c, s = math.cos(hand), math.sin(hand)
    for a, b, half, above in HAND:
        m = (a + b) / 2
        rows.append([(lips[0] + c * m, lips[1] + s * m, (b - a) / 2, half, hand, lips[2] + above)])
    return np.vstack(rows)


def room(
    parts: np.ndarray,
    middle: np.ndarray,
    half: np.ndarray,
    top: np.ndarray,
    turn: np.ndarray | float = 0.0,
) -> np.ndarray:
    """How far each part is from each box, to the side or upwards, whichever is larger; negative
    inside. `parts`: rows as from outline(), in the frame of the boxes. `turn`: of each box."""
    east, north = np.moveaxis(parts[:, None, :2] - middle, 2, 0)
    c, s = np.cos(turn), np.sin(turn)
    dx, dy = c * east + s * north, c * north - s * east  # as a box looks
    c, s = np.cos(parts[:, None, 4] - turn), np.sin(parts[:, None, 4] - turn)
    length, width = parts[:, None, 2], parts[:, None, 3]
    a, b = half[:, 0], half[:, 1]
    beside = np.max(
        (
            np.abs(dx) - a - np.abs(c) * length - np.abs(s) * width,
            np.abs(dy) - b - np.abs(s) * length - np.abs(c) * width,
            np.abs(c * dx + s * dy) - length - np.abs(c) * a - np.abs(s) * b,
            np.abs(c * dy - s * dx) - width - np.abs(s) * a - np.abs(c) * b,
        ),
        axis=0,
    )
    return np.maximum(beside, parts[:, None, 5] - top)
