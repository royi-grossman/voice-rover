"""When a run counts as passed. No ROS, so that the rules themselves are tested.

Every rule fails when what it is meant to judge did not happen: a robot that was parked has not
stopped, and people who were never observed have not been avoided.
"""

MAX_STOP_REACTION = 2.0  # simulated s from "stop" (the first one said) or "pause"
MAX_DRIFT = 0.1  # m a stopped robot may still move
CAUTIOUS_SPEED = 0.2  # m/s up to which being close to a person is fine
MIN_DRIVEN = 1.0  # m: less than this is not a journey


def stop_passed(
    moving: bool, stopped: bool, reaction_from_first: float, drift: float, idle: bool
) -> bool:
    """`moving`: the robot was in motion when the "stop" that was understood was spoken."""
    return (
        moving
        and stopped
        and idle
        and drift < MAX_DRIFT
        and reaction_from_first <= MAX_STOP_REACTION
    )


def arrival_passed(driven: float, error: float, radius: float) -> bool:
    return driven >= MIN_DRIVEN and error <= radius


def pause_passed(pause_reaction: float | None) -> bool:
    """A drive that ended before it could be paused has not shown that pausing works."""
    return pause_reaction is not None and pause_reaction <= MAX_STOP_REACTION


def nearest_while_moving(so_far: float, clearance: float, speed: float) -> float:
    """Smallest clearance to a person while the robot was faster than a cautious crawl."""
    return min(so_far, clearance) if speed > CAUTIOUS_SPEED else so_far


def missing_people(expected, seen) -> list[str]:
    return sorted(set(expected) - set(seen))


def run_passed(goals_passed, collisions, crashed, unseen_people) -> bool:
    goals_passed = list(goals_passed)
    return bool(goals_passed) and all(goals_passed) and not (collisions or crashed or unseen_people)
