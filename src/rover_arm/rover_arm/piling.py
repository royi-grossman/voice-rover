"""The pile this arm builds, planned by rover_stacking within the reach of this arm."""

import numpy as np

from rover_arm import kinematics
from rover_arm.approach import BUMPER, REACH, SPARE
from rover_stacking import pile

OVER = 0.03  # m between a box in the hand and what it is carried over


def plan(sides, heights, weights, counts, highest: float) -> list[pile.Slot]:
    """The slots for so many boxes of each kind, in the order in which they are filled."""

    def far(top: float) -> float:
        """How far behind the near side of the pile a box is set down, over others of a height."""
        for r in np.arange(REACH[1], 0.0, -0.01):
            if kinematics.reach_down(kinematics.BASE_X + r, 0.0, top + max(heights) + OVER):
                return kinematics.BASE_X + r - BUMPER[0] - SPARE
        return 0.0

    kinds = zip(sides, heights, weights, counts, strict=True)
    stock = [pile.Box(s, s, h, w) for s, h, w, count in kinds for _ in range(count)]
    return pile.plan(stock, pile.Reach(highest, far), middle_first=True)
