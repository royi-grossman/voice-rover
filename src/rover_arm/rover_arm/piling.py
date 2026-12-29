"""The pile this arm builds, planned by rover_stacking within the reach of this arm."""

import numpy as np

from rover_arm import kinematics
from rover_arm.approach import BUMPER, REACH, SPARE
from rover_stacking import pile

OVER = 0.03  # m between a box in the hand and what it is carried over
BESIDE, ALONG = 0.18, 0.45  # m from the middle of the pile: from there on and so far a wall counts
UPRIGHT = 0.3  # m that a wall is seen to go up
MANY = 30  # points on a strip of 2 cm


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
