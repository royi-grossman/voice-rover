"""The pile this arm builds, planned by rover_stacking within the reach of this arm."""

import itertools
import math

import numpy as np

from rover_arm import kinematics
from rover_arm.approach import BUMPER, CORNER, REACH, SPARE, TURNING, Leg, Pose
from rover_stacking import pile, yard

OVER = 0.03  # m between a box in the hand and what it is carried over
BESIDE, ALONG = 0.18, 0.45  # m from the middle of the pile: from there on and so far a wall counts
UPRIGHT = 0.3  # m that a wall is seen to go up
MANY = 30  # points on a strip of 2 cm
SPARES = (0.03, 0.01)  # m between the pile and the zone in which it stops: the second if it must
SLOW = 0.15  # m/s, near things
SWING = 0.1  # m to the side of its slot: so far a box may be when it is already low
SWINGING = 0.03  # m a box in the hand may swing out while it is carried
EDGE = [(a, b) for a in (-1, -0.5, 0, 0.5, 1) for b in (-1, -0.5, 0, 0.5, 1)]
# m around the middle lines of the arm: its thickest part, the elbow, and 5 mm
ARM = 0.046
CARRIED = 0.03  # m between a box in the hand and what it passes over, and between two lids
CAMERA = (0.085, -0.18, 1.15)  # m, the middle of the robot to its head
# The tag, m: from the middle of the square, to either side, its lower black edge above the floor.
# And how far from its normal it is read.
TAG, TAG_ANGLE = (0.55, 0.16, 0.69), 1.22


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


def passed(robot: Pose, spot: tuple[float, float], size, others) -> float:
    """The highest of the others that the arm passes over on its way from where it is folded, on
    the right of the robot, to a spot in its frame, with a box of that size in the hand. 0 if there
    is none. `others`: x, y, half their sides, top and the turn of each, in the outer frame."""
    reach = math.hypot(spot[0] - kinematics.BASE_X, spot[1])
    wide = math.hypot(*size[:2]) / 2 + SWINGING
    last = math.atan2(spot[1], spot[0] - kinematics.BASE_X)
    highest = 0.0
    for x, y, half, top, turn in others:
        at = Pose(x, y, turn)
        edge = [at.out(a * half[0], b * half[1]) for a, b in EDGE]
        ahead, left = np.array([robot.into(*p) for p in edge]).T
        ahead = ahead - kinematics.BASE_X
        away, angle = np.hypot(ahead, left), np.arctan2(left, ahead)
        beyond = np.maximum(np.abs(np.angle(np.exp(1j * (angle - last / 2 + math.pi / 4)))) 
                            - (last / 2 + math.pi / 4), 0.0)  # fmt: skip
        near = (away < reach + wide) & (away * np.sin(np.minimum(beyond, math.pi / 2)) < wide)
        if near.any():
            highest = max(highest, top)
    return highest


def corners(others: list[pile.Slot], walls: list[float], behind: float) -> np.ndarray:
    """Points on the boxes, the walls beside the pile and the one `behind` it that carries the sign,
    N x 2 in the frame of the pile."""
    steps = (-0.5, -0.25, 0.0, 0.25, 0.5)
    boxes = [
        (o.x + a * o.size[0], o.y + b * o.size[1]) for o in others for a in steps for b in steps
    ]
    along = [(x, wall) for wall in walls for x in np.arange(-2.0, 0.6, 0.03)]
    along += [(behind, y) for y in np.arange(-1.5, 1.5, 0.03)]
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
    behind: float,
) -> list[Leg] | None:
    """The quickest way to `far` from a slot, from any side, if need be with a run-up. None if there
    is none that is clear."""
    points = corners(others, walls, behind)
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


def new_yard(sides, heights, weights, highest: float) -> yard.Yard:
    """Piles for the square and beside it, as this robot can build them, of boxes of these sizes."""
    kinds = zip(sides, heights, weights, strict=True)
    kinds = sorted((pile.Box(s, s, h, w) for s, h, w in kinds), key=lambda b: (-b.weight, b.size))
    return yard.Yard(kinds, highest, buildable)


def buildable(stack: yard.Stack, own, standing, floor: yard.Floor) -> bool:
    """Whether there is a place from which the arm sets down every box of the stack."""
    return next(stands(stack, own, standing, floor), None) is not None


def stands(stack: yard.Stack, own, standing, floor: yard.Floor):
    """Places from which the arm reaches all of the stack straight ahead, the least turned first.
    The robot gets there and turns there, nothing is in the zone in which it stops, the arm keeps
    clear of the finished piles, and the tag can be read over them."""
    near = [s for s in [*own, *standing] if s is not stack and _apart(s, stack) < 1.5]
    outlines = [
        (s.x + a * s.half[0], s.y + b * s.half[1])
        for s in near
        for a, b in itertools.product((-1, 0, 1), (-1, 0, 1))
    ]
    things = floor.things[np.hypot(*(floor.things - (stack.x, stack.y)).T) < 1.8]
    walls = things - (stack.x, stack.y)
    points = np.concatenate([np.array(outlines, float).reshape(-1, 2), things])
    reach = np.arange(REACH[1], 0.40, -0.05)
    highest = max([stack.top, *(s.top for s in near)])
    for turn in sorted(range(-75, 76, 3), key=abs):
        yaw = math.radians(turn)
        # Nor does it reach over a wall: nobody knows how high things on the map are.
        ahead = walls @ (-math.cos(yaw), -math.sin(yaw))
        aside = np.abs(walls @ (-math.sin(yaw), math.cos(yaw)))
        if ((ahead > 0) & (ahead < kinematics.BASE_X + REACH[1]) & (aside < ARM + 0.02)).any():
            continue
        for r in reach:
            far = kinematics.BASE_X + r
            stand = Pose(stack.x - far * math.cos(yaw), stack.y - far * math.sin(yaw), yaw)
            for run in (0.0, 0.2, 0.4, 0.6):
                start = Pose(*stand.out(-run, 0.0), yaw)
                if floor.passable(start.x, start.y) and clear(points, start, run, SPARES[1]):
                    break
            else:
                continue
            if _reads(stand, near) and _comes_down(stand, stack, r, highest, near, own):
                yield stand


def _apart(a: yard.Stack, b: yard.Stack) -> float:
    return math.hypot(a.x - b.x, a.y - b.y)


def _over(points: np.ndarray, stacks, spare: float) -> np.ndarray:
    """How far points, N x 3, are from being in one of the stacks, `spare` around these included.
    Negative: inside."""
    if not stacks:
        return np.full(len(points), np.inf)
    middle = np.array([(s.x, s.y) for s in stacks])
    half = np.array([s.half for s in stacks])
    beside = (np.abs(points[:, None, :2] - middle) - half).max(axis=2)
    above = points[:, None, 2] - np.array([s.top for s in stacks])
    return np.maximum(beside, above).min(axis=1) - spare


def _reads(stand: Pose, standing) -> bool:
    eye = np.array((*stand.out(*CAMERA[:2]), CAMERA[2]))
    if abs(math.atan2(eye[1], TAG[0] - eye[0])) > TAG_ANGLE:
        return False
    share = np.linspace(0, 1, 60)[:, None]
    corners = [np.array((TAG[0], side, TAG[2])) for side in (-TAG[1], TAG[1])]
    lines = np.concatenate([eye + share * (corner - eye) for corner in corners])
    return bool((_over(lines, standing, 0.0) > 0).all())


def _comes_down(stand: Pose, stack: yard.Stack, r: float, highest: float, near, own) -> bool:
    """Whether the arm reaches over everything and then down to every layer, clear of what is
    finished. Its own pile grows layer by layer and is never higher than the box in the hand."""
    height = stack.box.height
    finished = [s for s in near if all(s is not o for o in own)]
    top = highest + CARRIED + height
    for z in [*np.arange(height, top, 0.06), top]:
        joints = kinematics.reach_down(kinematics.BASE_X + r, 0.0, float(z))
        if joints is None:
            return False
        shoulder, elbow, wrist, _ = kinematics.links(joints)
        share = np.linspace(0, 1, 9)[:, None]
        lines = [
            np.array(a) + share * np.subtract(b, a) for a, b in ((shoulder, elbow), (elbow, wrist))
        ]
        line = np.concatenate(lines)
        x, y = stand.out(line[:, 0], line[:, 1])
        if (_over(np.column_stack((x, y, line[:, 2])), finished, ARM) < 0).any():
            return False
    return True
