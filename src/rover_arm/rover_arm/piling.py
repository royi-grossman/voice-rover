"""The pile this arm builds, planned by rover_stacking within the reach of this arm."""

import itertools
import math

import numpy as np

from rover_arm import kinematics, shape
from rover_arm.approach import BUMPER, CORNER, REACH, TURNING, Leg, Pose
from rover_stacking import pile, yard

OVER = 0.03  # m between a box in the hand and what it is carried over
BESIDE, ALONG = 0.18, 0.45  # m from the middle of the pile: from there on and so far a wall counts
UPRIGHT = 0.3  # m that a wall is seen to go up
HIGHEST = 0.52  # m: over every pile
MANY = 30  # points on a strip of 2 cm
HALF = (0.285, 0.23)  # m, from the middle of the robot to its front and to its side
PAST = 0.03  # m between its side and what it drives past
BACKS = (0.0, 0.3, 0.6)  # m it backs away first, if there is no other way
SPARES = (0.03, 0.01)  # m between the pile and the zone in which it stops: the second if it must
SLOW = 0.15  # m/s, near things
FAST = 0.4  # m/s, on the way to where it stands
STOPPING = 0.6  # s for every stop
TURNS = sorted(range(-75, 76, 3), key=abs)  # degrees from straight ahead, to stand in front of
REACHES = (REACH[1], 0.55, 0.50, 0.45)  # m from the axis of the arm to the box
RUNS = (0.0, 0.2, 0.4, 0.6)  # m
SWING = 0.1  # m to the side of its slot: so far a box may be when it is already low
SWINGING = 0.03  # m a box in the hand may swing out while it is carried
EDGE = [(a, b) for a in (-1, -0.5, 0, 0.5, 1) for b in (-1, -0.5, 0, 0.5, 1)]
ARM = 0.046  # m to either side of the arm, where it passes a wall
# m the arm keeps from what is finished, if it comes exactly where it is sent. Its cable is soft:
# with 5 mm for that as well, some stacks between two walls would be out of reach.
SOLID, CABLE = 0.005, 0.003
KEEP = np.where([name.startswith("cable") for name in shape.NAMES], CABLE, SOLID)[:, None]
CARRIED = 0.03  # m between a box in the hand and what it passes over, and between two lids
CAMERA = (0.085, -0.18, 1.15)  # m, the middle of the robot to its head
# The tag, m: from the middle of the square, to either side, its lower black edge above the floor.
# And how far from its normal it is read.
TAG, TAG_ANGLE = (0.55, 0.16, 0.69), 1.22


def walls(points: np.ndarray, others: list[pile.Slot] = ()) -> list[float]:
    """Where a wall stands to the left and to the right of the square, as y in its frame. `points`:
    what the depth camera sees, N x 3, in that frame. `others`: the boxes there, which are none."""
    found = []
    near = points[(np.abs(points[:, 0]) < ALONG) & (points[:, 2] > 0.1)]
    for x, y, half in {(o.x, o.y, o.size[0] / 2) for o in others}:
        box = (np.abs(near[:, :2] - (x, y)) < half + 0.04).all(axis=1)
        near = near[~box | (near[:, 2] > HIGHEST)]
    for side in (1, -1):
        beside = side * near[:, 1]
        for strip in np.arange(BESIDE, 1.0, 0.02):
            heights = near[(beside >= strip) & (beside < strip + 0.02), 2]
            if len(heights) >= MANY and np.ptp(heights) > UPRIGHT:
                found.append(side * float(strip))
                break
    return found


def stacks(slots: list[pile.Slot]) -> list[tuple[float, float, tuple, float]]:
    """What stands there: x, y, size and top of every stack."""
    highest: dict[tuple[float, float], pile.Slot] = {}
    for s in slots:
        if (s.x, s.y) not in highest or highest[s.x, s.y].top < s.top:
            highest[s.x, s.y] = s
    return [(x, y, s.size[:2], s.top) for (x, y), s in highest.items()]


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


def clear(points: np.ndarray, start: Pose, far: float, spare: float) -> bool:
    """Whether the robot can drive so far straight ahead without one of the points getting into the
    zone in which the collision monitor stops it, or close to its side, and turn at the end. That
    zone is narrower than the robot."""
    ahead, left = start.into(points[:, 0], points[:, 1])
    if ((ahead > 0) & (ahead < far + BUMPER[0] + spare) & (abs(left) < BUMPER[1] + spare)).any():
        return False
    if far and ((ahead > -HALF[0]) & (ahead < far + HALF[0]) & (abs(left) < HALF[1] + PAST)).any():
        return False
    return not (np.hypot(ahead - far, left) < CORNER + spare).any()


def new_yard(sides, heights, weights, highest: float) -> yard.Yard:
    """Piles for the square and beside it, as this robot can build them, of boxes of these sizes."""
    kinds = zip(sides, heights, weights, strict=True)
    kinds = sorted((pile.Box(s, s, h, w) for s, h, w in kinds), key=lambda b: (-b.weight, b.size))
    return yard.Yard(kinds, highest, buildable)


def buildable(stack: yard.Stack, own, standing, floor: yard.Floor) -> bool:
    """Whether there is a place from which the arm sets down every box of the stack."""
    return next(stands(stack, own, standing, floor), None) is not None


def stands(stack: yard.Stack, own, standing, floor: yard.Floor):
    """Places from which the arm reaches all of the stack straight ahead, the least turned first,
    each with the run-up it needs, m. The robot gets there and turns there, nothing is in the zone
    in which it stops, the arm keeps clear of the finished piles, and the tag can be read over
    them."""
    around = _Around(stack, own, standing, floor)
    for turn in TURNS:
        for r in REACHES:
            if found := around.stand(turn, r):
                yield found


class _Around:
    """What is around a stack, to find out where to stand for it."""

    def __init__(self, stack: yard.Stack, own, standing, floor: yard.Floor):
        self._stack, self._own, self._floor = stack, own, floor
        self._near = [s for s in [*own, *standing] if s is not stack and _apart(s, stack) < 1.5]
        things = floor.things[np.hypot(*(floor.things - (stack.x, stack.y)).T) < 1.8]
        self._walls = things - (stack.x, stack.y)
        self.points = np.concatenate([_outlines(self._near), things])
        self._highest = max([stack.top, *(s.top for s in self._near)])

    def stand(self, turn: int, r: float) -> tuple[Pose, float] | None:
        """`turn`: from straight ahead, degrees. `r`: m from the axis of the arm to the stack."""
        yaw, stack = math.radians(turn), self._stack
        # Nor does it reach over a wall: nobody knows how high things on the map are.
        ahead = self._walls @ (-math.cos(yaw), -math.sin(yaw))
        aside = np.abs(self._walls @ (-math.sin(yaw), math.cos(yaw)))
        if ((ahead > 0) & (ahead < kinematics.BASE_X + REACH[1]) & (aside < ARM + 0.02)).any():
            return None
        far = kinematics.BASE_X + r
        stand = Pose(stack.x - far * math.cos(yaw), stack.y - far * math.sin(yaw), yaw)
        for run in RUNS:
            start = Pose(*stand.out(-run, 0.0), yaw)
            if self._floor.passable(start.x, start.y) and clear(self.points, start, run, SPARES[1]):
                break
        else:
            return None
        if not _reads(stand, self._near):
            return None
        if not _comes_down(stand, stack, r, self._highest, self._near, self._own):
            return None
        return stand, run


def _outlines(stacks) -> np.ndarray:
    steps = itertools.product((-1, 0, 1), (-1, 0, 1))
    points = [
        (s.x + a * s.half[0], s.y + b * s.half[1])
        for s, (a, b) in itertools.product(stacks, list(steps))
    ]
    return np.array(points, float).reshape(-1, 2)


def approach(
    robot: Pose, frame: pile.Frame, stack: yard.Stack, own, standing, floor: yard.Floor
) -> tuple[list[Leg], float] | None:
    """The quickest way to a place from which the robot can build the stack, and the run-up at its
    end, m: so far it has to back away before it can turn. None if there is none."""
    around = _Around(stack, own, standing, floor)
    first = Pose(*frame.into(robot.x, robot.y), kinematics.wrap(robot.yaw - frame.yaw))
    points = np.concatenate([_outlines([*own, *standing, stack]), floor.things])
    for back in BACKS:
        here = Pose(*first.out(-back, 0.0), first.yaw)
        behind = Pose(first.x, first.y, first.yaw + math.pi)
        if back and not (floor.passable(here.x, here.y) and clear(points, behind, back, SPARES[1])):
            continue
        if way := _way(here, frame, stack, around, points):
            return [*([Leg(to=frame.out(here.x, here.y))] if back else []), *way[0]], way[1]
    return None


def _way(here: Pose, frame: pile.Frame, stack, around, points) -> tuple[list[Leg], float] | None:
    """The quickest one of a turn, a straight line, a turn and the run-up."""
    ways = []
    for turn, r, run in itertools.product(TURNS, REACHES, RUNS):
        yaw, back = math.radians(turn), kinematics.BASE_X + r + run
        first = stack.x - back * math.cos(yaw), stack.y - back * math.sin(yaw)
        distance = math.dist(first, (here.x, here.y))
        heading = math.atan2(first[1] - here.y, first[0] - here.x) if distance > 0.03 else yaw
        turns = [abs(kinematics.wrap(heading - here.yaw)), abs(kinematics.wrap(yaw - heading))]
        cost = sum(turns) / TURNING + sum(t > 0.03 for t in turns) * STOPPING
        cost += distance / FAST + (run / SLOW + STOPPING if run else 0.0)
        ways.append((cost + (r == REACH[1]) * 0.2, turn, r, run, distance, heading))
    known = {}
    for _, turn, r, run, distance, heading in sorted(ways):
        begin = Pose(here.x, here.y, heading)
        if distance > 0.03 and not clear(points, begin, distance, SPARES[1]):
            continue
        if (turn, r) not in known:
            known[turn, r] = around.stand(turn, r)
        if not known[turn, r] or known[turn, r][1] != run:
            continue
        stand, _ = known[turn, r]
        yaw = kinematics.wrap(stand.yaw + frame.yaw)
        legs = [Leg(yaw=yaw)]
        if distance > 0.03:
            to = Leg(to=frame.out(*stand.out(-run, 0.0)))
            legs = [Leg(yaw=kinematics.wrap(heading + frame.yaw)), to, *legs]
        if run:
            legs.append(Leg(to=frame.out(stand.x, stand.y)))
        return legs, run
    return None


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
    finished = [
        s
        for s in near
        if math.dist((s.x, s.y), (stack.x, stack.y)) < r + 0.3 and all(s is not o for o in own)
    ]
    top = highest + CARRIED + height
    middle = np.array([(s.x, s.y) for s in finished]).reshape(-1, 2)
    half = np.array([s.half for s in finished]).reshape(-1, 2)
    tops = np.array([s.top for s in finished])
    hand = math.remainder(-stand.yaw, math.pi / 2)  # parallel to the pile
    for z in [*np.arange(height, top, 0.06), top]:
        joints = kinematics.reach_down(kinematics.BASE_X + r, 0.0, float(z), hand)
        if joints is None:
            return False
        parts = shape.outline(joints)
        parts[:, 0], parts[:, 1] = stand.out(parts[:, 0], parts[:, 1])
        parts[:, 4] += stand.yaw
        if (shape.room(parts, middle, half, tops) < KEEP).any():
            return False
    return True
