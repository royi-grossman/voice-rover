"""How close the arm and what it carries come to boxes that stand, from what the simulator knows."""

import math

import numpy as np

from rover_arm import kinematics
from rover_arm.approach import Pose

HAND = 0.08  # m, its cover is square
FOREARM = 0.045  # m, half of its thickness


def corners(x: float, y: float, yaw: float, size) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    ends = [(i * size[0] / 2, j * size[1] / 2) for i, j in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
    return np.array([(x + c * a - s * b, y + s * a + c * b) for a, b in ends])


def apart(one: np.ndarray, other: np.ndarray) -> float:
    """Between two rectangles seen from above, at least. Negative where they overlap."""
    gaps = []
    for sides in (one, other):
        for i in (0, 1):
            across = (sides[i + 1] - sides[i]) / np.linalg.norm(sides[i + 1] - sides[i])
            a, b = one @ across, other @ across
            gaps += [a.min() - b.max(), b.min() - a.max()]
    return max(gaps)


def parts(joints, robot: Pose) -> list[tuple[str, np.ndarray, float]]:
    """The hand and the forearm: name, outline from above, height of the underside. The robot is
    taken to stand level."""
    x, y, z = kinematics.position(joints)
    yaw = robot.yaw + joints[0] - joints[5]
    result = [("hand", corners(*robot.out(x, y), yaw, (HAND, HAND)), z)]
    _, elbow, wrist, _ = kinematics.links(joints)
    for share in np.linspace(0.0, 1.0, 8):
        ax, ay, az = np.array(elbow) * (1 - share) + np.array(wrist) * share
        square = corners(*robot.out(ax, ay), yaw, (2 * FOREARM, 2 * FOREARM))
        result.append(("forearm", square, az - FOREARM))
    return result


def room(moving: list[tuple[str, np.ndarray, float]], standing: list[tuple]) -> tuple:
    """The smallest distance, to the side or upwards, whichever is larger, with the name of the part
    and of the box. `standing`: name, outline and height of the lid of each."""
    return min(
        (max(apart(outline, box), low - top), part, name)
        for part, outline, low in moving
        for name, box, top in standing
    )
