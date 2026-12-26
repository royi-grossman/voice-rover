"""How the robot follows one person: whom, how closely, and what to do when they are lost.

No ROS in here. The mission passes on what the camera sees and carries out the effects. Nav2 does
the driving (`Chase`, with a goal that moves along), and the robot stands still by having no goal.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from enum import Enum, auto

# All distances are between the middle of the robot and the middle of the person.
NEAR = 1.25  # m: closer than this the robot stops, whatever Nav2 is still doing
FAR = 1.7  # m: a robot that stands only sets off when the person is farther away than this
SHORT = 1.1  # m the goal lies in front of the person, whose own place no plan can reach
WALKING = 0.2  # m/s
LEAD = 0.8  # s: behind somebody who walks away, the goal is this far ahead in time
MAX_LEAD = 0.45  # m
FACE = 0.6  # rad: a standing robot turns when the person is farther to the side than this
ASTRAY = 0.8  # rad: a driving robot that has turned this far from the person turns back to them
VIEW = 0.96  # rad to either side that the camera sees
IN_FRONT = 6.0  # m within which somebody can be meant by "me"
FRESH = 0.5  # s since the camera saw somebody who counts as in view
LOST_AFTER = 1.5  # s without the person before the robot goes to look
FIND_RADIUS = 2.0  # m around the last seen position where a new track may be the same person
NEARER = 1.0  # m: somebody who turns up closer to the robot than that is somebody passing by
IN_THE_WAY = 0.6  # m from the line to the person: somebody nearer to it hides them
CLEAR_AFTER = 1.5  # s after the way is clear in which the person should be seen again
TOO_NEAR = 1.0  # m: the camera does not recognise somebody who stands as near as that
PATIENCE = 20.0  # s to wait for somebody who stands in between, all in all
BLIND_AFTER = 3.0  # s without any news from the camera
BLOCKED_AFTER = 10.0  # s without getting anywhere
RETRY = 0.5  # s between chases that lead nowhere


@dataclass(frozen=True)
class Person:
    id: int
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    unseen: float = 0.0


@dataclass(frozen=True)
class Robot:
    x: float
    y: float
    yaw: float

    def distance(self, person: Person) -> float:
        return math.hypot(person.x - self.x, person.y - self.y)

    def bearing(self, person: Person) -> float:
        """To the left is positive."""
        angle = math.atan2(person.y - self.y, person.x - self.x)
        return math.remainder(angle - self.yaw, math.tau)


@dataclass(frozen=True)
class Chase:
    """Drive after a moving goal, starting with this one."""

    token: int
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class MoveGoal:
    """The goal of the running chase has moved."""

    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class DriveTo:
    token: int
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Turn:
    token: int
    angle: float


@dataclass(frozen=True)
class Halt:
    """End the running goal; the robot stands."""


class News(Enum):
    WAITING = auto()  # somebody stands in between
    LOST = auto()
    FOUND = auto()  # the same person
    MAYBE_FOUND = auto()  # a new track where the person was lost
    GAVE_UP = auto()
    BLOCKED = auto()
    BLIND = auto()


class Phase(Enum):
    STANDING = auto()
    CHASING = auto()
    TURNING = auto()
    WAITING = auto()  # for somebody in between to move on
    GOING = auto()  # to where the person was last seen
    LOOKING = auto()  # around, from there


SEARCHING = (Phase.GOING, Phase.LOOKING)


def in_view(people: Sequence[Person], robot: Robot) -> list[Person]:
    """Those who can be meant by "follow me", nearest first."""
    seen = [
        p
        for p in people
        if p.unseen <= FRESH and robot.distance(p) <= IN_FRONT and abs(robot.bearing(p)) <= VIEW
    ]
    return sorted(seen, key=robot.distance)


NUMBERS = ("no", "one", "two", "three", "four", "five", "six")


def whereabouts(person: Person, robot: Robot) -> str:
    """Where a person is, said so that the user can check who is meant."""
    bearing = robot.bearing(person)
    side = "ahead" if abs(bearing) < 0.35 else "on the left" if bearing > 0 else "on the right"
    metres = max(1, min(round(robot.distance(person)), len(NUMBERS) - 1))
    return f"{side}, {NUMBERS[metres]} metre{'s' if metres > 1 else ''} away"


def short_of(robot: Robot, x: float, y: float, gap: float) -> tuple[float, float, float]:
    """The point `gap` in front of (x, y) as seen from the robot, looking there."""
    yaw = math.atan2(y - robot.y, x - robot.x)
    gap = min(gap, math.hypot(x - robot.x, y - robot.y))
    return x - gap * math.cos(yaw), y - gap * math.sin(yaw), yaw


class Follower:
    """Follows the person it was made for. Every method returns effects and news, in order."""

    def __init__(self, person: Person, next_token: Callable[[], int]):
        self.person = person
        self.phase = Phase.STANDING
        self.distance = 0.0
        self._next_token = next_token
        self._stuck: tuple[float, Robot] | None = None  # since when, and where
        self._stuck_at = 0.0  # the same, but goes on while somebody stands in between
        self._robot: Robot | None = None
        self._not_before = 0.0  # when the next chase may start
        self._heard: float | None = None  # when the camera last reported
        self._side = 1.0  # to look first when they are lost: 1 is left
        self._others: set[int] = set()  # ids of people seen beside the one followed
        self._lost_at = 0.0
        self._hidden_at: float | None = None  # when somebody last stood in between
        self._very_near = False  # they stand so near that the camera loses them

    @property
    def searching(self) -> bool:
        return self.phase in SEARCHING

    @property
    def waiting(self) -> bool:
        return self.phase is Phase.WAITING

    def on_people(self, people: Sequence[Person], robot: Robot, now: float) -> list:
        self._heard, self._robot = now, robot
        mine = next((p for p in people if p.id == self.person.id), None)
        lost = self.searching or self.waiting
        if mine and mine.unseen <= LOST_AFTER:
            if not lost:
                return self._keep_up(mine, people, robot)
            if mine.unseen > 0.0:
                return []
            return [*self._stand(), News.FOUND, *self._keep_up(mine, people, robot)]
        if not lost:
            self._lost_at, self._hidden_at, self._very_near = now, None, False
            self._stuck, self._not_before = None, 0.0  # not getting anywhere is no fault now
        if hiding := self._in_between(people, robot):
            self._hidden_at = now
            self._others |= {p.id for p in hiding}
            self._very_near = min(robot.distance(p) for p in hiding) < TOO_NEAR
        elif self._very_near:
            # Still there, unless somebody is seen who has stepped aside.
            self._very_near = not any(p.unseen == 0.0 and robot.distance(p) < FAR for p in people)
            self._hidden_at = now
        if not lost:
            return self._wait() if hiding else self._search(robot)
        candidate = self._same_person(people, robot)
        if candidate is None:
            if self.waiting and (now - self._hidden_at > CLEAR_AFTER or not self._patient):
                return self._search(robot)
            return []
        return [*self._stand(), News.MAYBE_FOUND, *self._keep_up(candidate, people, robot)]

    def remember(self, people: Sequence[Person]) -> None:
        """While paused: keeps an eye on the person without going anywhere."""
        self.phase = Phase.STANDING
        self.person = next((p for p in people if p.id == self.person.id), self.person)
        self._heard = None

    def watch(self, now: float) -> list:
        """Called regularly: a camera that has gone silent must not leave the robot driving."""
        if self._heard is None:
            self._heard = now
        return [*self._stand(), News.BLIND] if now - self._heard > BLIND_AFTER else []

    def on_done(self, reached: bool) -> list:
        """The goal of the current phase has ended by itself."""
        match self.phase:
            case Phase.CHASING:
                self.phase = Phase.STANDING
                # Without a plan to follow Nav2 may also report that it has arrived.
                if not reached or self.distance > FAR:
                    self._no_progress(self._robot)
                    self._not_before = self._heard + RETRY
            case Phase.TURNING:
                self.phase = Phase.STANDING
            case Phase.GOING:  # as near as it gets
                return self._look_around()
            case Phase.LOOKING:
                self.phase = Phase.STANDING
                hidden = self._hidden_at and self._heard - self._hidden_at <= CLEAR_AFTER
                if hidden and self._patient:
                    return self._wait()
                return [News.GAVE_UP]
        return []

    # -- keeping up -----------------------------------------------------------------------------

    def _keep_up(self, person: Person, people: Sequence[Person], robot: Robot) -> list:
        self.person = person
        self._others |= {p.id for p in people if p.id != person.id}
        self.distance = robot.distance(person)
        if self.distance <= FAR:
            self._stuck, self._not_before = None, 0.0
        elif self._stuck:
            since, place = self._stuck
            if math.dist((place.x, place.y), (robot.x, robot.y)) > 0.3:
                self._stuck = None
            elif self._in_between(people, robot) and self._heard - self._stuck_at < PATIENCE:
                self._stuck = (self._heard, place)
            elif self._heard - since > BLOCKED_AFTER:
                return [*self._stand(), News.BLOCKED]
        if self.distance < NEAR and self.phase is Phase.CHASING:
            return self._stand()
        aside = abs(robot.bearing(person))
        if self.phase is Phase.CHASING and aside <= ASTRAY:
            return [MoveGoal(*self._goal(robot))]
        halt = []
        if self.phase is Phase.CHASING:
            # Avoiding somebody else has turned the robot away. It would lose the person by itself.
            self._no_progress(robot)
            halt = self._stand()
        if self.phase is Phase.STANDING and aside > FACE:
            self.phase = Phase.TURNING
            return [*halt, Turn(self._next_token(), robot.bearing(person))]
        if self.phase is Phase.STANDING and self.distance > FAR and self._heard >= self._not_before:
            self.phase = Phase.CHASING
            return [Chase(self._next_token(), *self._goal(robot))]
        return []

    def _no_progress(self, robot: Robot) -> None:
        if self._stuck is None:
            self._stuck, self._stuck_at = (self._heard, robot), self._heard

    def _goal(self, robot: Robot) -> tuple[float, float, float]:
        """Short of the person. Nav2 slows down towards the goal and would fall back behind somebody
        who walks, so the goal leads by the part of their speed that takes them away.
        """
        p = self.person
        way = (p.x - robot.x) * p.vx + (p.y - robot.y) * p.vy
        away = way / max(robot.distance(p), 0.1)
        lead = min(away * LEAD, MAX_LEAD) if away > WALKING else 0.0
        return short_of(robot, p.x, p.y, SHORT - lead)

    def _stand(self) -> list:
        """Ends whatever goal is running, and makes its result stale."""
        idle = self.phase in (Phase.STANDING, Phase.WAITING)
        self.phase = Phase.STANDING
        if idle:
            return []
        self._next_token()
        return [Halt()]

    # -- the person is out of sight -------------------------------------------------------------

    @property
    def _patient(self) -> bool:
        return self._heard - self._lost_at < PATIENCE

    def _in_between(self, people: Sequence[Person], robot: Robot) -> list[Person]:
        """Those who hide the place where the person is or was last seen.

        Somebody new only a little nearer may be the person.
        """
        far, there = robot.distance(self.person), robot.bearing(self.person)
        hiding = []
        for p in people:
            if p.id == self.person.id or p.unseen > LOST_AFTER:
                continue
            near, aside = robot.distance(p), robot.bearing(p) - there
            nearer = near < (far if p.id in self._others else far - NEARER)
            if nearer and math.cos(aside) > 0.0 and near * abs(math.sin(aside)) < IN_THE_WAY:
                hiding.append(p)
        return hiding

    def _wait(self) -> list:
        """Stand and keep looking there: whoever is in the way will move on."""
        halt = self._stand()
        self.phase = Phase.WAITING
        return [*halt, News.WAITING]

    def _search(self, robot: Robot) -> list:
        halt = self._stand()
        p = self.person
        # Which way they went, seen from here; where they were, if they stood still.
        across = (p.x - robot.x) * p.vy - (p.y - robot.y) * p.vx
        moved = math.hypot(p.vx, p.vy) > WALKING
        self._side = math.copysign(1.0, across if moved else robot.bearing(p))
        if robot.distance(p) <= FAR:
            return [*halt, News.LOST, *self._look_around()]
        # Not onto the spot itself: they may be standing there, unrecognised.
        x, y, yaw = short_of(robot, p.x, p.y, SHORT)
        self.phase = Phase.GOING
        return [*halt, News.LOST, DriveTo(self._next_token(), x, y, yaw)]

    def _look_around(self) -> list:
        """One full turn, towards the side first where the person is more likely to be."""
        self.phase = Phase.LOOKING
        return [Turn(self._next_token(), self._side * math.tau)]

    def _same_person(self, people: Sequence[Person], robot: Robot) -> Person | None:
        """Somebody new where the person was lost, if there is only one it could be.

        Whoever was seen beside the person is somebody else.
        """
        near = [
            p
            for p in people
            if p.unseen == 0.0
            and p.id not in self._others
            and math.hypot(p.x - self.person.x, p.y - self.person.y) <= FIND_RADIUS
            and robot.distance(p) > robot.distance(self.person) - NEARER
        ]
        return near[0] if len(near) == 1 else None
