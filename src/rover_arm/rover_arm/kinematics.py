"""Closed-form kinematics of the arm for a hand that points straight down.

Angles are in radians, lengths in metres, positions in base_footprint. The lengths are those of
rover_description/urdf/arm.xacro. MoveIt plans between the postures computed here, so that every
grasp uses the same one: elbow up, forearm roll at zero.
"""

import itertools
import math

BASE_X = 0.205  # the flange of the arm
SHOULDER_Z = 0.42
UPPER = 0.38
FOREARM = 0.36
TOOL = 0.115  # wrist axis to the lips of the suction cups

JOINTS = tuple(f"arm_{n}_joint" for n in ("pan", "shoulder", "elbow", "roll", "wrist", "tool"))
LOWER = (-3.5, -0.7, 0.0, -2.8, -0.6, -3.1)
UPPER_LIMIT = (3.5, 2.2, 2.7, 2.8, 2.4, 3.1)

# Where a carried box travels: right of the arm in front of the mast, 25 mm above the plate and so
# above the rim beside it, out of the lidars' plane and of the camera's view for driving. Should the
# vacuum fail, it drops onto the plate and stands behind the rim. The hand points along the pan.
TRAVEL_TCP, TRAVEL_YAW = (BASE_X, -0.16, 0.48), -math.pi / 2


def wrap(angle: float) -> float:
    return math.remainder(angle, math.tau)


def reach_down(x: float, y: float, z: float, yaw: float = 0.0) -> tuple[float, ...] | None:
    """Joint angles with the hand pointing down at (x, y, z), None if out of reach.

    The cups form a square, but the wrist camera has its side, so of the two ways half a turn apart
    the one with the smaller angle of the tool joint is taken.
    """
    pan = math.atan2(y, x - BASE_X)
    r = math.hypot(x - BASE_X, y)
    h = z + TOOL - SHOULDER_Z  # of the wrist above the shoulder
    d = math.hypot(r, h)
    if not abs(UPPER - FOREARM) + 1e-6 < d < UPPER + FOREARM - 1e-6:
        return None
    inner = math.acos((UPPER**2 + d**2 - FOREARM**2) / (2 * UPPER * d))
    shoulder = math.atan2(r, h) - inner  # from the vertical, elbow above the line to the wrist
    elbow = math.pi - math.acos((UPPER**2 + FOREARM**2 - d**2) / (2 * UPPER * FOREARM))
    wrist = math.pi - shoulder - elbow
    tool = wrap(pan - yaw)
    if abs(tool) > math.pi / 2:
        tool = wrap(tool + math.pi)
    joints = (pan, shoulder, elbow, 0.0, wrist, tool)
    within = all(a <= q <= b for a, q, b in zip(LOWER, joints, UPPER_LIMIT, strict=True))
    return joints if within else None


def position(joints) -> tuple[float, float, float]:
    """Where the middle of the lips is."""
    pan, a, elbow, roll, wrist, _ = joints
    b = a + elbow
    along = FOREARM + TOOL * math.cos(wrist)  # the forearm
    bent, aside = (TOOL * math.sin(wrist) * f(roll) for f in (math.cos, math.sin))
    r = UPPER * math.sin(a) + along * math.sin(b) + bent * math.cos(b)
    z = SHOULDER_Z + UPPER * math.cos(a) + along * math.cos(b) - bent * math.sin(b)
    x, y = r * math.cos(pan) - aside * math.sin(pan), r * math.sin(pan) + aside * math.cos(pan)
    return BASE_X + x, y, z


def links(joints) -> list[tuple[float, float, float]]:
    """Shoulder, elbow, wrist and the middle of the lips."""
    pan, shoulder, elbow, *_ = joints
    points, r, z, angle = [(BASE_X, 0.0, SHOULDER_Z)], 0.0, SHOULDER_Z, 0.0
    for length, turn in ((UPPER, shoulder), (FOREARM, elbow)):
        angle += turn
        r += length * math.sin(angle)
        z += length * math.cos(angle)
        points.append((BASE_X + r * math.cos(pan), r * math.sin(pan), z))
    return [*points, position(joints)]


def points_down(joints) -> bool:
    _, shoulder, elbow, roll, wrist, _ = joints
    return abs(shoulder + elbow + wrist - math.pi) < 0.02 and abs(roll) < 0.02


def straight(start, points, yaw: float | None = None) -> list[tuple[float, ...]]:
    """Postures from `start` along straight lines through points, the hand pointing down. They end
    where the arm does not reach any further. `yaw`: of the hand at the last point, else as it is.
    """
    x, y, z = position(start)
    along = [(x, y, z), *points]
    steps = [max(1, math.ceil(math.dist(a, b) / 0.01)) for a, b in itertools.pairwise(along)]
    pan, tool = start[0], start[5]
    first = pan - tool
    turn = 0.0 if yaw is None else math.remainder(yaw - first, math.pi)
    postures, done = [tuple(start)], 0
    for a, b, count in zip(along, along[1:], steps, strict=False):
        for i in range(1, count + 1):
            done += 1
            share = i / count
            spot = [p + share * (q - p) for p, q in zip(a, b, strict=True)]
            joints = reach_down(*spot, first + turn * done / sum(steps))
            if joints is None:
                return postures
            # Half a turn of the hand makes no difference to a box, but takes long.
            tool += math.remainder(joints[5] - tool, math.pi)
            if not LOWER[5] <= tool <= UPPER_LIMIT[5]:
                return postures
            postures.append((*joints[:5], tool))
    return postures


TRAVEL = reach_down(*TRAVEL_TCP, TRAVEL_YAW)
BACK, HIGH = 0.30, 0.66  # m from the shoulder, and above the floor: where the arm swings round


def ways(start, goal) -> list[list[tuple[float, ...]]]:
    """Postures to go through, the simplest way first: directly, or drawn back at either end.

    Straight lines through the joint angles between two postures with the hand pointing down keep
    it pointing down, because the angles of shoulder, elbow and wrist always add up to half a turn.
    """

    def back(joints):
        pan, tool, z = joints[0], joints[5], position(joints)[2]
        x, y = BASE_X + BACK * math.cos(pan), BACK * math.sin(pan)
        drawn = reach_down(x, y, min(max(z, HIGH), 0.8), pan)
        return (pan, *drawn[1:5], tool)

    start, goal = tuple(start), tuple(goal)
    first, last = back(start), back(goal)
    return [
        [start, *between, goal] for between in ([], [first], [last], [first, last])
    ]  # fmt: skip
