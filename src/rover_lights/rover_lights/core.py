"""Which colour the robot's lamps show. No ROS in here."""

from __future__ import annotations

# rover_interfaces/msg/MissionStatus
NAVIGATING, EXPLORING, PAUSED, SUCCEEDED, FAILED = 1, 2, 3, 4, 5
DOCKING, CHARGING, UNDOCKING, FOLLOWING, HANDLING = 6, 7, 8, 9, 20
MOVING = {NAVIGATING, EXPLORING, DOCKING, UNDOCKING, FOLLOWING}

WHITE = (0.55, 0.6, 0.7)  # resting
GREEN = (0.1, 1.0, 0.25)  # driving on its own
AMBER = (1.0, 0.65, 0.0)  # paused
RED = (1.0, 0.08, 0.05)  # failed
CYAN = (0.0, 0.85, 1.0)  # charging
PURPLE = (0.7, 0.2, 1.0)  # following somebody
ORANGE = (1.0, 0.4, 0.0)  # the arm is working
HEADLAMP, DARK = (1.0, 0.95, 0.75), (0.12, 0.12, 0.13)

COLOURS = {
    NAVIGATING: GREEN,
    EXPLORING: GREEN,
    DOCKING: GREEN,
    UNDOCKING: GREEN,
    PAUSED: AMBER,
    FAILED: RED,
    CHARGING: CYAN,
    FOLLOWING: PURPLE,
    HANDLING: ORANGE,
}


def lamps(state: int) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """The colour of the status strips and of the headlamps in a mission state. The headlamps are
    on only while it drives."""
    return COLOURS.get(state, WHITE), HEADLAMP if state in MOVING else DARK
