"""What to do, step by step, after the robot has run into something it cannot see. No ROS here.

The pushing itself is told by rover_blackbox.core.Stall: told to drive, the lidar's picture does
not change.
"""

from __future__ import annotations

import math

SPEED = 0.2  # m/s commanded forwards, from which a standstill counts
PAUSE = 1.0  # s after "stop", until navigation has let go of the wheels
BACK_SPEED = 0.1  # m/s
BACK_TIME = 5.0  # s: half a metre
AHEAD = 0.45  # m from the middle of the robot to the middle of what it ran into
SIDE = 0.5  # m, of the square then kept out


class Reaction:
    """idle -> pausing -> backing -> idle. Time comes from outside, in seconds."""

    def __init__(self) -> None:
        self.state = "idle"
        self._since = 0.0
        self._obstacle: tuple[float, float] | None = None

    def bumped(self, now: float, pose: tuple[float, float, float] | None) -> bool:
        """True if this is a new bump. `pose` is where the robot stands, x, y, yaw on the map."""
        if self.state != "idle":
            return False
        self.state, self._since = "pausing", now
        self._obstacle = None
        if pose:
            x, y, yaw = pose
            self._obstacle = (x + AHEAD * math.cos(yaw), y + AHEAD * math.sin(yaw))
        return True

    def cancel(self) -> None:
        """Somebody said stop: the robot stays where it is."""
        self.state = "idle"

    def step(self, now: float) -> tuple[float | None, tuple[float, float, float, float] | None]:
        """The speed to command now (None: none), and once, at the end, the square to keep out."""
        if self.state == "pausing" and now - self._since >= PAUSE:
            self.state, self._since = "backing", now
        if self.state != "backing":
            return None, None
        if now - self._since < BACK_TIME:
            return -BACK_SPEED, None
        self.state = "idle"
        if self._obstacle is None:
            return 0.0, None
        x, y = self._obstacle
        half = SIDE / 2
        return 0.0, (x - half, y - half, x + half, y + half)
