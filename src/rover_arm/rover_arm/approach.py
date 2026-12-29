"""Driving the last half metre: turn, straight ahead, turn. No ROS in here."""

import math
from dataclasses import dataclass

from rover_arm.kinematics import BASE_X, wrap

BUMPER = (0.465, 0.2)  # m, the front corners of the zone in which the collision monitor stops it
CORNER = 0.37  # m from the middle of the robot, for turning on the spot
SPARE = 0.02  # m
# m between the arm's pan axis and a box: nearer the elbow folds too far, further it cannot lift it.
REACH = (0.30, 0.60)
MOST = math.radians(50)  # from square to the table, and to turn before driving
SIDEWAYS = math.radians(60)  # from straight ahead of the robot to the box
FURTHEST = 2.0  # m
TURNING = 0.8  # rad/s


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    def into(self, x: float, y: float) -> tuple[float, float]:
        """A point of the outer frame, seen from this pose."""
        dx, dy = x - self.x, y - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return c * dx + s * dy, -s * dx + c * dy

    def out(self, x: float, y: float) -> tuple[float, float]:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * x - s * y, self.y + s * x + c * y


@dataclass(frozen=True)
class Leg:
    """Turn to `yaw`, or drive to a point in the direction the robot faces (backwards if behind)."""

    yaw: float | None = None
    to: tuple[float, float] | None = None


def plan(robot: Pose, goal: Pose) -> list[Leg]:
    """In front of a table, turning on the spot is safe and driving a curve is not."""
    distance = math.hypot(goal.x - robot.x, goal.y - robot.y)
    if distance < 0.03:
        return [Leg(yaw=goal.yaw)]
    heading = math.atan2(goal.y - robot.y, goal.x - robot.x)
    return [Leg(yaw=heading), Leg(to=(goal.x, goal.y)), Leg(yaw=goal.yaw)]


def after(robot: Pose, legs: list[Leg]) -> Pose:
    """Where the robot stands when it has driven them."""
    for leg in legs:
        x, y = leg.to or (robot.x, robot.y)
        robot = Pose(x, y, robot.yaw if leg.yaw is None else leg.yaw)
    return robot


def direct(
    robot: Pose, table: Pose, box: tuple[float, float], speed: float, spare: float = SPARE
) -> list[Leg] | None:
    """The quickest way to where the arm reaches a box on the table: one turn at most, then
    forwards. None if there is none. `table`: the middle of its front edge, looking away from it.
    """
    best, least = None, math.inf
    for turn in sorted((math.radians(d) for d in range(-50, 51, 2)), key=abs):
        yaw = wrap(robot.yaw + turn)
        askew = abs(wrap(yaw - table.yaw - math.pi))
        room, _ = table.into(robot.x, robot.y)
        if askew > MOST or (turn and room < CORNER + spare):
            continue
        for i in range(int(FURTHEST / 0.02) + 1):
            far = 0.02 * i
            cost = abs(turn) / TURNING + far / speed
            if cost >= least:
                break
            stand = Pose(robot.x + far * math.cos(yaw), robot.y + far * math.sin(yaw), yaw)
            room, _ = table.into(stand.x, stand.y)
            if far and room < BUMPER[0] * math.cos(askew) + BUMPER[1] * math.sin(askew) + spare:
                break
            ahead, left = stand.into(*box)
            within = REACH[0] <= math.hypot(ahead - BASE_X, left) <= REACH[1]
            if within and abs(math.atan2(left, ahead - BASE_X)) <= SIDEWAYS:
                best, least = (yaw if turn else None, (stand.x, stand.y) if far else None), cost
                break
    if best is None:
        return None
    yaw, to = best
    return [*([Leg(yaw=yaw)] if yaw is not None else []), *([Leg(to=to)] if to else [])]


def step(
    robot: Pose, leg: Leg, speed: float, turning: float = TURNING
) -> tuple[float, float] | None:
    """Velocities (forward, turning) for this moment, None once the leg is done."""
    if leg.yaw is not None:
        error = wrap(leg.yaw - robot.yaw)
        if abs(error) < 0.02:
            return None
        return 0.0, math.copysign(min(max(3.0 * abs(error), 0.12), turning), error)
    ahead, left = robot.into(*leg.to)
    if abs(ahead) < 0.008:
        return None
    sign = math.copysign(1.0, ahead)
    turn = max(-0.3, min(0.3, 2.0 * math.atan2(left, max(abs(ahead), 0.15)) * sign))
    return sign * min(max(3.0 * abs(ahead), 0.04), speed), turn
