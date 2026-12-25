"""When a run counts as passed. No ROS, so that the rules themselves are tested.

Every rule fails when what it is meant to judge did not happen: a robot that was parked has not
stopped, and people who were never observed have not been avoided.
"""

MAX_STOP_REACTION = 2.0  # simulated s from "stop" (the first one said) or "pause"
MAX_DRIFT = 0.1  # m a stopped robot may still move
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


def missing_people(expected, seen) -> list[str]:
    return sorted(set(expected) - set(seen))


def run_passed(goals_passed, collisions, crashed, unseen_people) -> bool:
    goals_passed = list(goals_passed)
    return bool(goals_passed) and all(goals_passed) and not (collisions or crashed or unseen_people)


MIN_RIGHT = 0.8  # share of the time on the right person's heels
MIN_DISTANCE = 0.7  # m between the middles of robot and person: 0.3 m between their surfaces
STANDS = 0.02  # m/s
TYPICAL_DISTANCE = (1.0, 2.2)  # m, while the person walks and stands


def follow_passed(score: dict) -> bool:
    """`score` is the report of a FollowScore. Following somebody else for a moment is a failure."""
    low, high = TYPICAL_DISTANCE
    return _kept_clear(score) and low <= score["distance_median_m"] <= high


def _kept_clear(score: dict) -> bool:
    return (
        score["right_person"] >= MIN_RIGHT
        and score["wrong_person"] == 0.0
        and score["distance_min_m"] is not None
        and score["distance_min_m"] >= MIN_DISTANCE
    )


def meeting_passed(score: dict) -> bool:
    """The person walks up to the robot, so the distance is theirs to choose. The robot stands."""
    return (
        _kept_clear(score)
        and score["speed_when_near_max"] is not None
        and score["speed_when_near_max"] <= STANDS
    )


def search_passed(score: dict, said_lost: bool, ending: str, still: bool) -> bool:
    """After losing somebody: say so, then either find that person or give up and stand."""
    return (
        said_lost
        and score["wrong_person"] == 0.0
        and (ending == "found" or (ending == "gave up" and still))
    )
