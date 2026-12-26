"""What to do, step by step, after the robot has run into something it cannot see. No ROS here.

The pushing itself is told by rover_blackbox.core.Stall: told to drive, the lidar's picture does
not change.
"""

from __future__ import annotations

import math

SPEED = 0.2  # m/s commanded forwards, from which a standstill counts
PAUSE = 1.0  # s after "stop", until navigation has let go of the wheels
BACK_SPEED = 0.1  # m/s
BACK_TIME = 8.0  # s: 0.8 m, room for the controller to steer past the square
REST = 2.0  # s standing, until SLAM has corrected what the spinning wheels made the robot believe
# m from where the robot then stands to the middle of the square kept out: the way it backed and
# half a metre from the place of the bump.
AHEAD = 1.25
SIDE = 0.5  # m, of the square


def square(pose: tuple[float, float, float]) -> tuple[float, float, float, float]:
    """The square to keep out, seen from where the robot (x, y, yaw) stands after backing off."""
    x, y, yaw = pose
    cx, cy = x + AHEAD * math.cos(yaw), y + AHEAD * math.sin(yaw)
    half = SIDE / 2
    return cx - half, cy - half, cx + half, cy + half


class Reaction:
    """idle -> pausing -> backing -> resting -> idle. Time comes from outside, in seconds."""

    def __init__(self) -> None:
        self.state = "idle"
        self._since = 0.0

    def bumped(self, now: float) -> bool:
        """True if this is a new bump."""
        if self.state != "idle":
            return False
        self.state, self._since = "pausing", now
        return True

    def cancel(self) -> None:
        """Somebody said stop: the robot stays where it is."""
        self.state = "idle"

    def step(self, now: float) -> tuple[float | None, bool]:
        """The speed to command now (None: none), and True once, when it is time to mark."""
        if self.state == "pausing" and now - self._since >= PAUSE:
            self.state, self._since = "backing", now
        if self.state == "backing":
            if now - self._since < BACK_TIME:
                return -BACK_SPEED, False
            self.state, self._since = "resting", now
            return 0.0, False
        if self.state == "resting" and now - self._since >= REST:
            self.state = "idle"
            return None, True
        return None, False
