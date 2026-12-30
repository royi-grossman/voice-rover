"""Feels by the gyroscope whether the arm lifts the robot.

The arm is stiff and the robot light: when a held box comes down on an edge, no joint lags behind.
It is the front of the robot that rises, and then the robot slides back without its wheels turning.
Once that was 11 cm, and the box stood that far in front of its slot.
"""

LIFTED = 0.01  # rad since the start of a movement. Without a touch it was never above 0.005.
LONGEST = 0.1  # s between two messages; after a longer gap it is not known how far it turned


class Tilt:
    def __init__(self) -> None:
        self.angle = 0.0  # rad, nose down positive. It drifts: only differences count.
        self._last: float | None = None

    def turned(self, stamp: float, rate: float) -> None:
        """`rate`: rad/s about the axis to the left."""
        if self._last is not None and 0.0 < stamp - self._last <= LONGEST:
            self.angle += rate * (stamp - self._last)
        self._last = stamp

    def lifted(self, before: float) -> bool:
        """Whether the robot was tilted since `angle` was `before`, to either side."""
        return abs(self.angle - before) > LIFTED
