"""When a run counts as passed. No ROS, so that the rules themselves are tested.

Every rule fails when what it is meant to judge did not happen: a robot that was parked has not
stopped, and people who were never observed have not been avoided.
"""

MAX_STOP_REACTION = 2.0  # simulated s from the end of the first "stop" or "pause" said
MAX_DRIFT = 0.1  # m a stopped robot may still move
CAUTIOUS_SPEED = 0.2  # m/s up to which being close to a person is fine
PLACED_WITHIN = 0.4  # m from a delivered box to the point before a sign without a square
MAX_TILT = 30.0  # degrees a box may lean at any moment: one that turns over is not held well
MIN_DRIVEN = 1.0  # m: less than this is not a journey
MIN_ARRIVED = 0.5  # share of the camera's messages that must reach their readers
PASSING = 1.5  # m between the robot and a person who walks past it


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


def put_off_passed(warned: bool, charged: bool, waited: bool, arrived: bool) -> bool:
    """A task put off for charging: the robot says why, charges, waits, and then finishes it."""
    return warned and charged and waited and arrived


def walked_past(clearance: float) -> bool:
    """Whether a person came near enough to have been in the way at all, without a contact."""
    return 0.0 < clearance <= PASSING


def tour_passed(expected, visits, radius: float) -> bool:
    """`visits`: (place, distance driven since the last one, error) at every arrival announced."""
    return [place for place, _, _ in visits] == list(expected) and all(
        arrival_passed(driven, error, radius) for _, driven, error in visits
    )


def asked_passed(answered: bool, drift: float, idle: bool) -> bool:
    """The robot asked about a name it does not know, and did not set off."""
    return answered and idle and drift < MAX_DRIFT


def nearest_while_moving(so_far: float, clearance: float, speed: float) -> float:
    """Smallest clearance to a person while the robot was faster than a cautious crawl."""
    return min(so_far, clearance) if speed > CAUTIOUS_SPEED else so_far


def missing_people(expected, seen) -> list[str]:
    return sorted(set(expected) - set(seen))


def blind_sensors(taken: int, arrived: dict[str, int]) -> list[str]:
    """`taken`: pictures the camera took; `arrived`: how many of each kind reached their readers.

    Large messages can be dropped on the way without any error, see docker/fastdds.xml.
    """
    return sorted(name for name, n in arrived.items() if not taken or n < MIN_ARRIVED * taken)


def run_passed(goals_passed, collisions, crashed, unseen_people, blind) -> bool:
    goals_passed = list(goals_passed)
    faults = collisions or crashed or unseen_people or blind
    return bool(goals_passed) and all(goals_passed) and not faults


MIN_RIGHT = 0.8  # share of the time on the right person's heels
MIN_RIGHT_HIDDEN = 0.5  # the same when somebody hides the person for 8 s
MIN_DISTANCE = 0.7  # m between the middles of robot and person: 0.3 m between their surfaces
STANDS = 0.02  # m/s
TYPICAL_DISTANCE = (1.0, 2.2)  # m, while the person walks and stands


def follow_passed(score: dict) -> bool:
    """`score` is the report of a FollowScore. Following somebody else for a moment is a failure."""
    low, high = TYPICAL_DISTANCE
    return _kept_clear(score) and low <= score["distance_median_m"] <= high


def waiting_passed(score: dict) -> bool:
    """Somebody stood in between for a while. The person is out of sight then, but not given up."""
    return _kept_clear(score, MIN_RIGHT_HIDDEN)


def _kept_clear(score: dict, right=MIN_RIGHT) -> bool:
    return (
        score["right_person"] >= right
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


MAX_FROM_SLOT = 15.0  # mm, of every box in a pile of one size, and the widest gap between two
MAX_TURNED = 2.0  # degrees, of every box in a pile


MAX_MOVED = 5.0  # mm, of a box that stood there before


def straight(pile: dict, mixed: bool = False) -> bool:
    """`pile`: the score of a PileCheck. `mixed`: piles of different sizes stand in one grid, so
    that the gaps between them are wider."""
    if not pile or pile["slots_taken"] != pile["boxes"] or pile["largest_tilt_deg"] > 1.0:
        return False
    placed = pile["furthest_from_slot_mm"] <= MAX_FROM_SLOT
    close = max(pile["gaps_mm"], default=0.0) <= MAX_FROM_SLOT
    return pile["largest_turn_deg"] <= MAX_TURNED and placed and (mixed or close)
