"""The pile this arm builds, planned by rover_stacking within the reach of this arm."""

import itertools
import math

import numpy as np

from rover_arm import kinematics
from rover_arm.approach import BUMPER, CORNER, REACH, SPARE, TURNING, Leg, Pose
from rover_stacking import pile

OVER = 0.03  # m between a box in the hand and what it is carried over
BESIDE, ALONG = 0.18, 0.45  # m from the middle of the pile: from there on and so far a wall counts
UPRIGHT = 0.3  # m that a wall is seen to go up
MANY = 30  # points on a strip of 2 cm
SPARES = (0.03, 0.01)  # m between the pile and the zone in which it stops: the second if it must
SLOW = 0.15  # m/s, near things
SWING = 0.1  # m to the side of its slot: so far a box may be when it is already low
AT_ONCE = 0.01  # rad, so much one box may be turned against those that stand there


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


def towards(frame: pile.Frame, slot: pile.Slot, yaw: float) -> pile.Frame:
    """The pile turned a little towards `yaw`, the direction of its sign, about one slot. If every
    box is only laid along the others, small errors add up, and the pile turns box by box."""
    turned = frame.yaw + min(max(math.remainder(yaw - frame.yaw, math.tau), -AT_ONCE), AT_ONCE)
    x, y = frame.out(slot.x, slot.y)
    ahead, left = pile.Frame(0.0, 0.0, turned).out(slot.x, slot.y)
    return pile.Frame(x - ahead, y - left, turned)


def corners(others: list[pile.Slot], walls: list[float]) -> np.ndarray:
    """Points on the boxes and the walls, N x 2 in the frame of the pile."""
    steps = (-0.5, -0.25, 0.0, 0.25, 0.5)
    boxes = [
        (o.x + a * o.size[0], o.y + b * o.size[1]) for o in others for a in steps for b in steps
    ]
    along = [(x, wall) for wall in walls for x in np.arange(-2.0, 0.6, 0.03)]
    return np.array(boxes + along, float).reshape(-1, 2)


def clear(points: np.ndarray, start: Pose, far: float, spare: float) -> bool:
    """Whether the robot can drive so far straight ahead without one of the points getting into the
    zone in which the collision monitor stops it, and turn at the end."""
    ahead, left = start.into(points[:, 0], points[:, 1])
    if ((ahead > 0) & (ahead < far + BUMPER[0] + spare) & (abs(left) < BUMPER[1] + spare)).any():
        return False
    return not (np.hypot(ahead - far, left) < CORNER + spare).any()


def way(
    robot: Pose,
    frame: pile.Frame,
    slot: pile.Slot,
    far: float,
    others: list[pile.Slot],
    walls: list[float],
) -> list[Leg] | None:
    """The quickest way to `far` from a slot, from any side, if need be with a run-up. None if there
    is none that is clear."""
    points = corners(others, walls)
    here = Pose(*frame.into(robot.x, robot.y), kinematics.wrap(robot.yaw - frame.yaw))
    ways = []
    straight = math.atan2(slot.y - here.y, slot.x - here.x)
    for yaw in [straight, *np.radians(np.arange(-75, 76, 3))]:
        for run in (0.0, 0.2, 0.4, 0.6):
            back = far + run
            first = Pose(slot.x - back * math.cos(yaw), slot.y - back * math.sin(yaw), yaw)
            distance = math.hypot(first.x - here.x, first.y - here.y)
            heading = math.atan2(first.y - here.y, first.x - here.x) if distance > 0.03 else yaw
            turns = abs(kinematics.wrap(heading - here.yaw)) + abs(kinematics.wrap(yaw - heading))
            cost = turns / TURNING + (distance + run) / SLOW
            ways.append((cost, distance, heading, first, run))
    ways.sort(key=lambda w: w[0])
    for spare, (_, distance, heading, first, run) in itertools.product(SPARES, ways):
        begin = Pose(here.x, here.y, heading)
        there = distance <= 0.03 or clear(points, begin, distance, spare)
        if there and clear(points, first, run, spare):
            yaw = kinematics.wrap(first.yaw + frame.yaw)
            legs = [Leg(yaw=yaw)]
            if distance > 0.03:
                turn = Leg(yaw=kinematics.wrap(heading + frame.yaw))
                legs = [turn, Leg(to=frame.out(first.x, first.y)), *legs]
            if run:
                end = (slot.x - far * math.cos(first.yaw), slot.y - far * math.sin(first.yaw))
                legs.append(Leg(to=frame.out(*end)))
            return legs
    return None
