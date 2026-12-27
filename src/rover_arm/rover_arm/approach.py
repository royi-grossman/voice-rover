"""Driving the last half metre: turn, straight ahead, turn. No ROS in here."""

import math
from dataclasses import dataclass

from rover_arm.kinematics import wrap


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


def step(robot: Pose, leg: Leg, speed: float) -> tuple[float, float] | None:
    """Velocities (forward, turning) for this moment, None once the leg is done."""
    if leg.yaw is not None:
        error = wrap(leg.yaw - robot.yaw)
        if abs(error) < 0.02:
            return None
        return 0.0, math.copysign(min(max(1.5 * abs(error), 0.12), 0.5), error)
    ahead, left = robot.into(*leg.to)
    if abs(ahead) < 0.008:
        return None
    sign = math.copysign(1.0, ahead)
    turn = max(-0.3, min(0.3, 2.0 * math.atan2(left, max(abs(ahead), 0.15)) * sign))
    return sign * min(max(abs(ahead), 0.03), speed), turn
