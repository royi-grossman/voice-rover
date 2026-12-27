"""The person who is followed, how they walk, and how well the robot kept up. No ROS in here."""

import math
import statistics
from collections import Counter
from dataclasses import dataclass

ARRIVED = 0.25  # m from a waypoint
SAME = 1.0  # m between a track and the true position of the person it stands for
CLOSE = 1.7  # m: from the first time it is this near the robot has caught up
COURTESY = 0.9  # m: the person stops here rather than walk into the robot
NEAR = 1.0  # m: at less than this the robot must not come any closer by itself
SETTLED = 3.0  # s a person has stood before the robot has to stand as well


@dataclass(frozen=True)
class Stage:
    x: float
    y: float
    speed: float
    rest: float = 0.0  # s to stand there


class Leader:
    """Walks through its stages once, in simulated time, and stands before and after."""

    def __init__(self, stages: list[Stage]):
        self.stages = stages
        self.next = 0
        self.walking = False
        self.held = False  # by a robot in the way
        self.wait_until = 0.0

    @property
    def finished(self) -> bool:
        return self.next >= len(self.stages)

    def command(self, x, y, yaw, now, robot=None) -> tuple[float, float]:
        """Forward and turn velocity, for the robot at (x, y) if it is known."""
        if not self.walking or self.finished or now < self.wait_until:
            return 0.0, 0.0
        stage = self.stages[self.next]
        if math.hypot(stage.x - x, stage.y - y) < ARRIVED:
            self.next += 1
            self.wait_until = now + stage.rest
            return 0.0, 0.0
        error = math.remainder(math.atan2(stage.y - y, stage.x - x) - yaw, math.tau)
        turn = max(-2.5, min(2.5, 3.0 * error))
        if robot:
            dx, dy = robot[0] - x, robot[1] - y
            distance = math.hypot(dx, dy)
            in_the_way = math.cos(yaw) * dx + math.sin(yaw) * dy > distance / 2  # within 60 degrees
            self.held = in_the_way and distance < COURTESY
        return (stage.speed if abs(error) < 0.5 and not self.held else 0.0), turn


def who(track: tuple[float, float], people: dict[str, tuple[float, float]]) -> str:
    """The person a track stands for, "nobody" for one that stands for none."""
    name = min(people, key=lambda n: math.dist(track, people[n]), default=None)
    return name if name and math.dist(track, people[name]) <= SAME else "nobody"


class FollowScore:
    def __init__(self, leader: str):
        self.leader = leader
        self.followed = Counter()
        self.distances: list[float] = []
        self.standing: list[tuple[float, float]] = []  # (distance, speed) while the leader stands
        self.near: list[float] = []  # speed of the robot when it is very near
        self._still_since: float | None = None

    def add_target(self, name: str) -> None:
        """Whom the robot followed at one moment; "out of sight" while it looks for them."""
        self.followed[name] += 1

    def add_distance(self, now: float, distance: float, leader_speed: float, speed: float) -> None:
        if not self.distances and distance > CLOSE:
            return
        self.distances.append(distance)
        if distance < NEAR:
            self.near.append(speed)
        if leader_speed > 0.05:
            self._still_since = None
            return
        self._still_since = now if self._still_since is None else self._still_since
        if now - self._still_since > SETTLED:
            self.standing.append((distance, speed))

    def report(self) -> dict:
        total = self.followed.total()
        others = total - self.followed[self.leader] - self.followed["out of sight"]
        d = sorted(self.distances)
        still = [s for _, s in self.standing]
        return {
            "samples": total,
            "right_person": round(self.followed[self.leader] / total, 3) if total else 0.0,
            "wrong_person": round(others / total, 3) if total else 0.0,
            "out_of_sight": round(self.followed["out of sight"] / total, 3) if total else 0.0,
            "distance_min_m": round(d[0], 2) if d else None,
            "distance_median_m": round(statistics.median(d), 2) if d else None,
            "distance_p90_m": round(d[int(0.9 * (len(d) - 1))], 2) if d else None,
            "distance_person_stands_m": (
                round(statistics.median(x for x, _ in self.standing), 2) if self.standing else None
            ),
            "speed_when_near_max": round(max(self.near), 2) if self.near else None,
            "speed_person_stands_max": round(max(still), 2) if still else None,
        }
