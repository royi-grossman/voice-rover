"""How the people of the detailed warehouse walk: the pose of every body part, from where they are.

Only looks. The people driver moves a plain body along its route, and the range sensors, the
physics and the benchmark see that body; a figure of eleven visible parts follows it. The feet
are planted in the world and stay there until the next step, so they never slide, whatever the
body does: walk, stop for the robot or turn round.
"""

import math

import numpy as np

HEIGHT = 0.85  # of the origin of the plain body above the floor

# Joints of the standing figure (assets/scripts/build_walker.py cuts it there), left side, metres.
HIP = np.array([0.0, 0.095, 0.90])
KNEE = np.array([0.003, 0.120, 0.50])
ANKLE = np.array([0.0, 0.125, 0.085])
SHOULDER = np.array([-0.03, 0.185, 1.45])
ELBOW = np.array([-0.012, 0.212, 1.14])
HEEL, BALL = -0.07, 0.17  # where the sole rolls, along the foot from the ankle

THIGH = float(np.linalg.norm(KNEE - HIP))
SHIN = float(np.linalg.norm(ANKLE - KNEE))
REACH = 0.997 * (THIGH + SHIN)

SIDES = {"left": 1.0, "right": -1.0}
PARTS = ("torso",) + tuple(
    f"{side}_{part}" for side in SIDES for part in ("thigh", "shin", "foot", "upper_arm", "forearm")
)

STANCE = 0.64  # share of a stride during which a foot is on the floor
STANDING = 0.05  # m/s, slower than this is not walking
QUICK_STEP = 0.35  # seconds, the step that ends a walk or turns on the spot


def step_length(speed: float) -> float:
    """People take shorter steps when they walk slowly: 0.48 m at 0.7 m/s, 87 steps a minute."""
    return 0.28 + 0.28 * speed


def turn_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def turn_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0, s], [0, 1.0, 0], [-s, 0, c]])


def frame(start, end, forward) -> np.ndarray:
    """Axes of a limb: z against its direction, x as far forward as that allows."""
    z = (start - end) / np.linalg.norm(start - end)
    y = np.cross(z, forward)
    y /= np.linalg.norm(y)
    return np.column_stack((np.cross(y, z), y, z))


def side_of(point: np.ndarray, sign: float) -> np.ndarray:
    return point * np.array([1.0, sign, 1.0])


def quaternion(m: np.ndarray) -> tuple[float, float, float, float]:
    """(w, x, y, z) of a rotation matrix."""
    w = math.sqrt(max(0.0, 1 + m[0, 0] + m[1, 1] + m[2, 2])) / 2
    x = math.sqrt(max(0.0, 1 + m[0, 0] - m[1, 1] - m[2, 2])) / 2
    y = math.sqrt(max(0.0, 1 - m[0, 0] + m[1, 1] - m[2, 2])) / 2
    z = math.sqrt(max(0.0, 1 - m[0, 0] - m[1, 1] + m[2, 2])) / 2
    return (
        w,
        math.copysign(x, m[2, 1] - m[1, 2]),
        math.copysign(y, m[0, 2] - m[2, 0]),
        math.copysign(z, m[1, 0] - m[0, 1]),
    )


def pitch_at(ahead: float) -> float:
    """Toes up when the foot lands in front of the body, heel up when it is left behind."""
    if ahead > 0.12:
        return -min(0.3, 1.8 * (ahead - 0.12))
    if ahead < -0.10:
        return min(0.6, 2.6 * (-ahead - 0.10))
    return 0.0


def ankle_over(spot: np.ndarray, yaw: float, pitch: float) -> np.ndarray:
    """The ankle of a foot that stands on `spot` and rolls over its heel or its ball."""
    pivot = np.array([BALL if pitch > 0 else HEEL, 0.0, -ANKLE[2]])
    return spot + turn_z(yaw) @ (pivot + turn_y(pitch) @ -pivot)


class Foot:
    def __init__(self, sign: float, spot: np.ndarray, yaw: float):
        self.sign = sign
        self.spot, self.yaw = spot, yaw  # the ankle above the place where the foot stands
        self.swing = None  # progress of the step, 0 to 1
        self.ankle, self.pitch = spot.copy(), 0.0


class Figure:
    """One walking person. Feed it the pose of the body, oldest first."""

    def __init__(self, name: str):
        self.name = name
        self.last = None
        self.speed = self.turn = 0.0
        self.pace = 0.0  # 0 standing, 1 walking
        self.travelled = 0.0  # since the last foot landed
        self.next = "left"
        self.drop = 0.0
        self.feet = {}

    def update(self, t: float, x: float, y: float, yaw: float) -> dict[str, tuple]:
        """The pose (rotation matrix, position) of every part at time t."""
        body = np.array([x, y, 0.0])
        if self.last is None or not 0 <= t - self.last[0] < 1.0:
            self.start(body, yaw)
            self.last = (t, body, yaw)
        dt = t - self.last[0]
        moved = float((body - self.last[1]) @ turn_z(yaw)[:, 0])
        turned = math.remainder(yaw - self.last[2], math.tau)
        self.last = (t, body, yaw)
        if dt > 0:
            blend = 1 - math.exp(-dt / 0.06)
            self.speed += (moved / dt - self.speed) * blend
            self.turn += (turned / dt - self.turn) * blend
            wanted = 1.0 if self.speed > STANDING else 0.0
            self.pace += (wanted - self.pace) * (1 - math.exp(-dt / 0.12))
            self.walk(body, yaw, max(0.0, moved), dt)
        return self.pose(body, yaw, dt)

    def start(self, body, yaw):
        self.speed = self.turn = self.pace = self.travelled = self.drop = 0.0
        self.feet = {
            side: Foot(sign, body + turn_z(yaw) @ side_of(ANKLE, sign), yaw)
            for side, sign in SIDES.items()
        }

    def ahead(self, foot: Foot, body, yaw) -> float:
        return float((foot.spot - body) @ turn_z(yaw)[:, 0])

    def walk(self, body, yaw, moved, dt):
        """Lift, carry and plant the feet."""
        length = step_length(self.speed)
        carry = 2 * (1 - STANCE) * length  # the body travels this far during a step
        walking = self.speed > STANDING
        self.travelled += moved
        if all(foot.swing is None for foot in self.feet.values()):
            if walking:
                rest = length - carry
                if self.travelled >= rest or self.pace < 0.6:
                    self.lift(self.next)
            else:
                side = max(self.feet, key=lambda s: self.misplaced(self.feet[s], body, yaw))
                if self.misplaced(self.feet[side], body, yaw) > 1.0:
                    self.lift(side)
        for side, foot in self.feet.items():
            if foot.swing is None:
                continue
            quick = dt / QUICK_STEP
            foot.swing += max(moved / carry, 0.0 if self.speed > 0.3 else quick)
            left = max(0.0, 1.0 - foot.swing)
            # Where the foot will stand: in front of where the body will be.
            front = self.pace * STANCE * length * 0.94 + left * carry * self.pace
            heading = yaw + self.turn * min(0.25, left * QUICK_STEP + 0.05) * (1 - self.pace)
            offset = side_of(ANKLE, foot.sign) + np.array([front, 0.0, 0.0])
            offset[1] *= 1 - 0.25 * self.pace  # walking feet come closer to the middle
            target, facing = body + turn_z(heading) @ offset, heading
            s = min(1.0, foot.swing)
            eased = s * s * (3 - 2 * s)
            start, start_yaw, start_pitch = foot.origin
            end_pitch = pitch_at(front - left * carry * self.pace)
            foot.ankle = start + (target - start) * eased
            foot.pitch = start_pitch * (1 - s) ** 2 + end_pitch * s**3
            clearance = (0.035 + 0.035 * self.pace) * math.sin(math.pi * s)
            # The lowest point of the sole stays above the floor.
            down = turn_y(foot.pitch) @ np.array([[HEEL, BALL], [0, 0], [-ANKLE[2]] * 2])
            foot.ankle[2] = -float(down[2].min()) + clearance
            foot.yaw = start_yaw + math.remainder(facing - start_yaw, math.tau) * eased
            if s >= 1.0:
                foot.swing = None
                foot.spot, foot.yaw = target, facing
                self.next = "right" if side == "left" else "left"
                self.travelled = 0.0

    def misplaced(self, foot, body, yaw) -> float:
        """How badly a standing person wants to move this foot, above 1: now."""
        home = body + turn_z(yaw) @ side_of(ANKLE, foot.sign)
        return (
            float(np.linalg.norm(foot.spot - home)) / 0.05
            + abs(math.remainder(foot.yaw - yaw, math.tau)) / 0.35
        )

    def lift(self, side):
        foot = self.feet[side]
        foot.swing = 0.0
        foot.origin = (foot.ankle.copy(), foot.yaw, foot.pitch)

    def pose(self, body, yaw, dt) -> dict[str, tuple]:
        for foot in self.feet.values():
            if foot.swing is None:
                foot.pitch = pitch_at(self.ahead(foot, body, foot.yaw))
                foot.ankle = ankle_over(foot.spot, foot.yaw, foot.pitch)
        upright = turn_z(yaw)
        # The hips come down as far as the longer leg needs, and rise again smoothly.
        lean = {s: float((f.ankle - body) @ upright[:, 0]) for s, f in self.feet.items()}
        sway = 0.012 * self.pace * math.tanh(4 * (lean["right"] - lean["left"]))
        needed = 0.022 * self.pace
        for foot in self.feet.values():
            hip = body + upright @ (side_of(HIP, foot.sign) + np.array([0, sway, 0]))
            across = min(REACH, math.hypot(*(foot.ankle - hip)[:2]))
            needed = max(needed, HIP[2] - foot.ankle[2] - math.sqrt(REACH**2 - across**2))
        self.drop = max(needed, self.drop + (needed - self.drop) * (1 - math.exp(-dt / 0.08)))
        base = body + upright @ np.array([0.0, sway, -self.drop])

        twist = 0.10 * self.pace * math.tanh(3 * (lean["left"] - lean["right"]))
        chest = upright @ turn_z(twist) @ turn_y(0.035 * self.pace)
        parts = {"torso": (chest, base + upright @ np.array([0, 0, HIP[2]]))}
        for side, foot in self.feet.items():
            parts |= self.leg(side, foot, base + upright @ side_of(HIP, foot.sign), yaw)
            other = lean["right" if side == "left" else "left"]
            parts |= self.arm(side, foot.sign, chest, parts["torso"][1], other - lean[side])
        return parts

    def leg(self, side, foot, hip, yaw) -> dict[str, tuple]:
        """Two bones between hip and ankle, the knee in front."""
        facing = yaw + math.remainder(foot.yaw - yaw, math.tau) / 2
        forward = turn_z(facing)[:, 0]
        line = foot.ankle - hip
        length = min(float(np.linalg.norm(line)), 0.9999 * (THIGH + SHIN))
        axis = line / np.linalg.norm(line)
        along = (THIGH**2 - SHIN**2 + length**2) / (2 * length)
        out = forward - axis * float(forward @ axis)
        out /= np.linalg.norm(out)
        knee = hip + axis * along + out * math.sqrt(max(0.0, THIGH**2 - along**2))
        rest = [side_of(p, foot.sign) for p in (HIP, KNEE, ANKLE)]
        ahead = np.array([1.0, 0, 0])
        thigh = frame(hip, knee, forward) @ frame(rest[0], rest[1], ahead).T
        shin = frame(knee, foot.ankle, forward) @ frame(rest[1], rest[2], ahead).T
        return {
            f"{side}_thigh": (thigh, hip),
            f"{side}_shin": (shin, knee),
            f"{side}_foot": (turn_z(foot.yaw) @ turn_y(foot.pitch), foot.ankle.copy()),
        }

    def arm(self, side, sign, chest, hips, swing) -> dict[str, tuple]:
        """Arms swing with the opposite leg."""
        middle = np.array([0, 0, HIP[2]])
        upper = chest @ turn_y(-0.55 * swing * self.pace - 0.02)
        shoulder = hips + chest @ (side_of(SHOULDER, sign) - middle)
        elbow = shoulder + upper @ (side_of(ELBOW, sign) - side_of(SHOULDER, sign))
        bend = 0.06 + self.pace * (0.22 + 0.35 * max(0.0, swing))
        return {
            f"{side}_upper_arm": (upper, shoulder),
            f"{side}_forearm": (upper @ turn_y(-bend), elbow),
        }


def standing(x: float, y: float, yaw: float) -> dict[str, tuple]:
    """The parts of a person who stands still."""
    return Figure("").update(0.0, x, y, yaw)
