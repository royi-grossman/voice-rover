"""What of an operator's wish may go to the motors. No ROS in here.

The result still passes the velocity smoother and the collision monitor: this only limits the
speed, stops when the input goes silent, and does not let a wish outlive a "stop".
"""

from __future__ import annotations

import math

FORWARD, BACKWARD = 0.4, 0.15  # m/s; backwards the robot sees less
TURN = 1.0  # rad/s
SILENCE = 0.4  # s without input, after which the robot is to stand
SETTLE = 0.6  # s that zero is still sent afterwards, so that the smoother brakes


def limit(value: float, low: float, high: float) -> float:
    return max(low, min(high, value)) if math.isfinite(value) else 0.0


class Manual:
    def __init__(self) -> None:
        self._wish = (0.0, 0.0)
        self._heard = -math.inf
        self._moved = -math.inf
        self._locked = False  # after "stop": until the operator has let go

    @property
    def driving(self) -> bool:
        return any(self._wish) and not self._locked

    def wish(self, linear: float, angular: float, now: float) -> bool:
        """Takes one input. True if the operator has just taken the wheel."""
        was = self.driving and now - self._heard <= SILENCE
        if now - self._heard > SILENCE:
            self._locked = False  # a pause counts as letting go
        self._heard = now
        self._wish = (limit(linear, -BACKWARD, FORWARD), limit(angular, -TURN, TURN))
        if not any(self._wish):
            self._locked = False
        return self.driving and not was

    def stop(self) -> None:
        """Somebody said stop: what is being held down does not count any more."""
        self._locked = True

    def command(self, now: float) -> tuple[float, float] | None:
        """The velocity to send now; None if there is nothing to say."""
        if self.driving and now - self._heard <= SILENCE:
            self._moved = now
            return self._wish
        return (0.0, 0.0) if now - self._moved <= SETTLE else None
