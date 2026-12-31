"""How close the arm and what it carries come to boxes that stand, from what the simulator knows."""

import numpy as np

from rover_arm import shape
from rover_arm.approach import Pose


def parts(joints, robot: Pose) -> np.ndarray:
    """The arm as in shape.outline(), where the robot stands. The robot is taken to stand level."""
    result = shape.outline(joints)
    result[:, 0], result[:, 1] = robot.out(result[:, 0], result[:, 1])
    result[:, 4] += robot.yaw
    return result


def carried(x: float, y: float, z: float, yaw: float, size) -> np.ndarray:
    """A box in the hand, as one more part. `z`: its underside."""
    return np.array([(x, y, size[0] / 2, size[1] / 2, yaw, z)])


def least(moving: np.ndarray, standing: list[tuple], cable: bool = False) -> tuple:
    """The smallest distance, to the side or upwards, whichever is larger, with the name of the part
    and of the box. `moving`: from parts(), and carried() after it if there is something in the
    hand. `standing`: name, x, y, yaw, size and height of the lid of each. `cable`: of the soft
    cable alone, else of everything but that."""
    names, x, y, yaw, sizes, tops = zip(*standing, strict=True)
    half = np.array([size[:2] for size in sizes]) / 2
    far = shape.room(moving, np.column_stack((x, y)), half, np.array(tops), np.array(yaw))
    named = [*shape.NAMES, "carried"][: len(moving)]
    far[[name.startswith("cable") != cable for name in named]] = np.inf
    part, box = np.unravel_index(far.argmin(), far.shape)
    return float(far[part, box]), named[part], names[box]
