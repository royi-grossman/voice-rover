"""The pile this arm builds, planned by rover_stacking within the reach of this arm."""

import math

import numpy as np

from rover_arm import kinematics
from rover_arm.approach import BUMPER, CORNER, REACH, SPARE, Pose
from rover_stacking import pile

OVER = 0.03  # m between a box in the hand and what it is carried over
BESIDE, ALONG = 0.18, 0.45  # m from the middle of the pile: from there on and so far a wall counts
UPRIGHT = 0.3  # m that a wall is seen to go up
MANY = 30  # points on a strip of 2 cm
SWING = 0.1  # m to the side of its slot: so far a box may be when it is already low


def plan(sides, heights, weights, counts, highest: float, widest: float) -> list[pile.Slot]:
    """The slots for so many boxes of each kind, in the order in which they are filled."""

    def far(top: float) -> float:
        """How far behind the near side of the pile a box is set down, over others of a height."""
        for r in np.arange(REACH[1], 0.0, -0.01):
            if kinematics.reach_down(kinematics.BASE_X + r, 0.0, top + max(heights) + OVER):
                return kinematics.BASE_X + r - BUMPER[0] - SPARE
        return 0.0

    kinds = zip(sides, heights, weights, counts, strict=True)
    stock = [pile.Box(s, s, h, w) for s, h, w, count in kinds for _ in range(count)]
    return pile.plan(stock, pile.Reach(highest, far, widest), middle_first=True)


def walls(points: np.ndarray) -> list[float]:
    """Where a wall stands to the left and to the right of the pile, as y in its frame. `points`:
    what the depth camera sees, N x 3, in that frame."""
    found = []
    near = points[(np.abs(points[:, 0]) < ALONG) & (points[:, 2] > 0.1)]
    for side in (1, -1):
        beside = side * near[:, 1]
        for strip in np.arange(BESIDE, 1.0, 0.02):
            heights = near[(beside >= strip) & (beside < strip + 0.02), 2]
            if len(heights) >= MANY and np.ptp(heights) > UPRIGHT:
                found.append(side * float(strip))
                break
    return found


def beside(slot: pile.Slot, others: list[pile.Slot]) -> bool:
    """Whether a box would come down next to others that already stand there."""
    return any(
        o.top > slot.z + 0.01
        and abs(o.x - slot.x) < (o.size[0] + slot.size[0]) / 2 + SWING
        and abs(o.y - slot.y) < (o.size[1] + slot.size[1]) / 2 + SWING
        for o in others
    )


def clear(stand: Pose, others: list[pile.Slot], walls: list[float]) -> bool:
    """Whether the robot can drive forwards to `stand` (in the frame of the pile) and turn there,
    without boxes or walls in the zone in which the collision monitor stops it."""
    if any(abs(stand.y - wall) < CORNER + SPARE for wall in walls):
        return False
    steps = (-0.5, -0.25, 0.0, 0.25, 0.5)
    points = [
        (o.x + a * o.size[0], o.y + b * o.size[1]) for o in others for a in steps for b in steps
    ]
    points += [(x, wall) for wall in walls for x in np.arange(-1.5, 0.6, 0.03)]
    return not any(
        0 < ahead < BUMPER[0] + SPARE and abs(left) < BUMPER[1] + SPARE
        for ahead, left in (stand.into(*point) for point in points)
    )


def stand(
    goal: Pose, frame: pile.Frame, slot: pile.Slot, others: list[pile.Slot], walls: list[float]
) -> Pose | None:
    """Where to stand instead of `goal` if something is in the way there: at the same distance from
    the slot, in the direction next to it that is clear. None if `goal` is, or if there is none."""
    x, y = frame.into(goal.x, goal.y)
    far, now = math.hypot(slot.x - x, slot.y - y), math.atan2(slot.y - y, slot.x - x)
    for turn in sorted((math.radians(d) for d in range(-150, 151, 3)), key=abs):
        yaw = now + turn
        there = Pose(slot.x - far * math.cos(yaw), slot.y - far * math.sin(yaw), yaw)
        if clear(there, others, walls):
            if not turn:
                return None
            return Pose(*frame.out(there.x, there.y), kinematics.wrap(yaw + frame.yaw))
    return None
