"""What happened in a recorded run, worked out from what the robot itself knew. No ROS in here.

Positions come from the robot's own estimate and people from its own tracks: nothing is judged
against the simulator's truth.
"""

from __future__ import annotations

import math
from bisect import bisect_left
from dataclasses import dataclass, field

# rover_interfaces/msg/MissionStatus
IDLE, NAVIGATING, EXPLORING, PAUSED, SUCCEEDED, FAILED, DOCKING, CHARGING, UNDOCKING = range(9)
FOLLOWING, HANDLING = 9, 20
BUSY = {NAVIGATING, EXPLORING, DOCKING, UNDOCKING, FOLLOWING, HANDLING}
OUTCOMES = {IDLE: "stopped", SUCCEEDED: "done", FAILED: "failed", CHARGING: "charging"}

MOVING = 0.05  # m/s
STANDING = 0.02  # m/s
WINDOW = 0.4  # s over which speed is taken


@dataclass
class Run:
    """One recording. Times are seconds of the robot's clock."""

    poses: list[tuple[float, float, float]] = field(default_factory=list)  # t, x, y
    people: list[tuple[float, list[tuple[float, float]]]] = field(default_factory=list)
    status: list[tuple[float, int, str]] = field(default_factory=list)  # t, state, place
    words: list[tuple[float, str, str]] = field(default_factory=list)  # t, who, text
    stops: list[float] = field(default_factory=list)
    orders: list[float] = field(default_factory=list)  # when the robot was told to go or look


@dataclass
class Leg:
    start: float
    end: float
    places: list[str]
    outcome: str
    metres: float


def position(run: Run, t: float) -> tuple[float, float] | None:
    """Where the robot was, between the poses around t."""
    times = [p[0] for p in run.poses]
    i = bisect_left(times, t)
    if (
        not run.poses
        or (i == 0 and t < times[0] - 1.0)
        or (i == len(times) and t > times[-1] + 1.0)
    ):
        return None
    if i == 0 or i == len(times):
        return run.poses[min(i, len(times) - 1)][1:]
    (a, ax, ay), (b, bx, by) = run.poses[i - 1], run.poses[i]
    share = (t - a) / (b - a) if b > a else 0.0
    return ax + share * (bx - ax), ay + share * (by - ay)


def speeds(run: Run) -> list[tuple[float, float]]:
    """(t, m/s) at every pose, over a short window so that one jitter does not count."""
    out, j = [], 0
    for t, x, y in run.poses:
        while run.poses[j][0] < t - WINDOW:
            j += 1
        t0, x0, y0 = run.poses[j]
        out.append((t, math.hypot(x - x0, y - y0) / (t - t0) if t - t0 > WINDOW / 2 else 0.0))
    return out


def driven(run: Run, start: float = -math.inf, end: float = math.inf) -> float:
    """Metres, counted in steps of 5 cm so that a standing robot's jitter adds nothing."""
    total, last = 0.0, None
    for t, x, y in run.poses:
        if not start <= t <= end:
            continue
        if last is None:
            last = (x, y)
        elif (step := math.dist(last, (x, y))) >= 0.05:
            total, last = total + step, (x, y)
    return total


def gaps(run: Run) -> list[tuple[float, float]]:
    """(t, metres) from the robot's centre to the nearest person it saw at that moment."""
    out = []
    for t, people in run.people:
        here = position(run, t)
        if here and people:
            out.append((t, min(math.dist(here, p) for p in people)))
    return out


def legs(run: Run) -> list[Leg]:
    """The stretches the robot was busy, and how each ended."""
    found: list[Leg] = []
    open_leg: tuple[float, list[str]] | None = None
    last_time = run.status[-1][0] if run.status else 0.0
    for t, state, place in run.status:
        if state in BUSY:
            # A new order that sends the robot elsewhere ends one stretch and begins the next.
            ordered = any(open_leg is not None and open_leg[0] < o <= t for o in run.orders)
            if ordered and open_leg is not None:
                start, places = open_leg
                elsewhere = place != (places[-1] if places else "")
                if elsewhere:
                    found.append(Leg(start, t, places, "replaced", driven(run, start, t)))
                    open_leg = None
            if open_leg is None:
                open_leg = (t, [place] if place else [])
            elif place and open_leg[1][-1:] != [place]:
                open_leg[1].append(place)
        elif open_leg is not None and state in OUTCOMES:
            start, places = open_leg
            found.append(Leg(start, t, places, OUTCOMES[state], driven(run, start, t)))
            open_leg = None
    if open_leg is not None:
        start, places = open_leg
        found.append(Leg(start, last_time, places, "still going", driven(run, start, last_time)))
    return found


def stop_reactions(run: Run) -> list[tuple[float, float | None]]:
    """For every stop said while driving: (t, seconds until the robot stood), None if it never
    did within the recording."""
    out = []
    moving = speeds(run)
    for said in run.stops:
        before = [v for t, v in moving if said - 0.3 <= t <= said]
        if not before or max(before) < MOVING:
            continue
        stood = next((t for t, v in moving if t > said and v < STANDING), None)
        out.append((said, None if stood is None else stood - said))
    return out


def summary(run: Run) -> dict:
    seconds = run.poses[-1][0] - run.poses[0][0] if run.poses else 0.0
    moving = speeds(run)
    steps = zip(moving, moving[1:], strict=False)
    driving = sum(b[0] - a[0] for a, b in steps if b[1] >= MOVING)
    near = gaps(run)
    speed_at = dict(moving)
    times = [t for t, _ in moving]

    def is_moving(t: float) -> bool:
        i = min(bisect_left(times, t), len(times) - 1)
        return speed_at[times[i]] >= MOVING

    while_moving = [d for t, d in near if is_moving(t)]
    return {
        "seconds": seconds,
        "metres": driven(run),
        "driving_seconds": driving,
        "closest": min((d for _, d in near), default=None),
        "closest_moving": min(while_moving, default=None),
    }
