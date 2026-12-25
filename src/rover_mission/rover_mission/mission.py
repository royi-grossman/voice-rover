"""What the robot does about commands, results and discoveries. No ROS in here.

Every event method returns the effects the caller has to carry out, in order. Goals carry a token;
a result with an old token belongs to something already abandoned and is ignored.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum, IntEnum

from rover_mission import following
from rover_mission.following import News


class Action(IntEnum):
    """Mirrors ``rover_interfaces/msg/VoiceCommand``."""

    UNKNOWN = 0
    GO_TO = 1
    EXPLORE = 2
    STOP = 3
    PAUSE = 4
    RESUME = 5
    REMEMBER = 6
    STATUS = 7
    LIST_PLACES = 8
    RETURN_HOME = 9
    FOLLOW = 12


class State(IntEnum):
    """Mirrors ``rover_interfaces/msg/MissionStatus``."""

    IDLE = 0
    NAVIGATING = 1
    EXPLORING = 2
    PAUSED = 3
    SUCCEEDED = 4
    FAILED = 5
    FOLLOWING = 9


class Outcome(Enum):
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELED = "canceled"


HOME = "home"
ACTIVE = (State.NAVIGATING, State.EXPLORING, State.FOLLOWING)
# Values of rover_interfaces/msg/Place.source.
TAG = 0


@dataclass(frozen=True)
class Place:
    name: str
    x: float
    y: float
    yaw: float
    source: int = TAG


@dataclass(frozen=True)
class Say:
    text: str


@dataclass(frozen=True)
class Navigate:
    token: int
    place: Place


@dataclass(frozen=True)
class Explore:
    token: int
    until_place: str = ""


@dataclass(frozen=True)
class Cancel:
    """Cancel every goal that is running or on its way.

    With `everything`, also goals that somebody else sent.
    """

    everything: bool = False


@dataclass(frozen=True)
class SaveHere:
    name: str


Following = following.Chase | following.MoveGoal | following.DriveTo | following.Turn
Effect = Say | Navigate | Explore | Cancel | SaveHere | Following


# Why following ended: for the status, and for the user.
NO_LONGER = {
    News.GAVE_UP: (
        "person lost",
        "I can't find the person any more, so I've stopped. Say follow me when I can see you.",
    ),
    News.BLOCKED: ("way blocked", "Sorry, I can't keep up. The way seems to be blocked."),
    News.BLIND: ("no camera", "I can't see anything any more, so I've stopped following."),
}


def spoken_list(names: Sequence[str]) -> str:
    if len(names) < 2:
        return "".join(names)
    return f"{', '.join(names[:-1])} and {names[-1]}"


class Mission:
    def __init__(
        self,
        threshold: float = 0.6,
        retries: int = 1,
        replan_distance: float = 0.3,
        signs: Sequence[str] = (),
    ):
        """`signs` are the names exploring can find. Empty: any name is worth looking for."""
        self._signs = {name.lower() for name in signs}
        self.state = State.IDLE
        self.distance = 0.0
        self.detail = ""
        self.threshold = threshold
        self._retries = retries
        self._replan_distance = replan_distance
        self._places: dict[str, Place] = {}
        self._announced: set[str] = set()
        # The task is "go to _place", or "explore everything" when _whole_building is set.
        self._place = ""
        self._whole_building = False
        self._target: Place | None = None
        self._token = 0
        self._failures = 0
        self._people: Sequence[following.Person] = ()
        self._people_at = 0.0
        self._robot: following.Robot | None = None
        self._follower: following.Follower | None = None  # also while paused

    @property
    def person(self) -> int:
        """Id of the person being followed, 0 for nobody."""
        return self._follower.person.id if self._follower else 0

    @property
    def place(self) -> str:
        return self._place

    def _lookup(self, name: str) -> Place | None:
        return self._places.get(name.lower())

    # -- commands -------------------------------------------------------------------------------

    def on_command(self, action: int, place: str = "", confidence: float = 1.0) -> list[Effect]:
        # Stopping is never second-guessed.
        if action == Action.STOP:
            return self._stop()
        # The parser names what it will not drive to: an unknown place, or two it cannot split.
        if action == Action.UNKNOWN and place.strip():
            name = place.strip()
            if " or " in name:
                return [Say(f"Did you say {name}?")]
            return [Say(f"I don't know a place called {name}.")]
        if action == Action.UNKNOWN or confidence < self.threshold or action not in list(Action):
            return [Say("Sorry, I didn't catch that. Could you say it again?")]
        place = place.strip()
        match Action(action):
            case Action.GO_TO:
                return self._go(place) if place else [Say("Where should I go?")]
            case Action.RETURN_HOME:
                return self._go(HOME)
            case Action.EXPLORE:
                return self._explore_building()
            case Action.FOLLOW:
                return self._follow()
            case Action.PAUSE:
                return self._pause()
            case Action.RESUME:
                return self._resume()
            case Action.REMEMBER:
                return [SaveHere(place)] if place else [Say("What should I call this place?")]
            case Action.STATUS:
                return [Say(self.describe())]
            case Action.LIST_PLACES:
                return [Say(self._list_places())]
        raise AssertionError(f"unhandled action {action}")

    def _stop(self) -> list[Effect]:
        self._abandon()
        self._place, self._whole_building, self._follower = "", False, None
        self._set(State.IDLE, "stopped")
        return [Cancel(everything=True), Say("Stopping.")]

    def _go(self, name: str) -> list[Effect]:
        known = self._lookup(name)
        if known is None and name == HOME:
            return [Say("I don't know where I started yet.")]
        if known is None and self._signs and name.lower() not in self._signs:
            # Only signs can be found by looking: whatever we were doing goes on.
            return [Say(f"I don't know a place called {name}.")]
        preempt = self._abandon()
        self._place = known.name if known else name
        self._whole_building, self._follower = False, None
        if known:
            opening = "Heading home." if name == HOME else f"Heading to {known.name}."
            return [*preempt, Say(opening), self._navigate(known)]
        return [
            *preempt,
            Say(f"I haven't seen {name} yet. I'll look for it."),
            self._explore(name),
        ]

    def _explore_building(self) -> list[Effect]:
        if self.state == State.EXPLORING and self._whole_building:
            return [Say("I'm already exploring.")]
        preempt = self._abandon()
        self._place, self._whole_building, self._follower = "", True, None
        return [*preempt, Say("Okay, exploring."), self._explore("")]

    def _pause(self) -> list[Effect]:
        if self.state == State.PAUSED:
            return [Say("I'm already paused.")]
        if self.state not in ACTIVE:
            return [Say("There's nothing to pause.")]
        self._abandon()
        self._set(State.PAUSED, "paused")
        return [Cancel(), Say("Pausing.")]

    def _resume(self) -> list[Effect]:
        if self.state in ACTIVE:
            return [Say("I'm already on it.")]
        if self.state != State.PAUSED:
            return [Say("There's nothing to resume.")]
        self._failures = 0
        if self._follower:
            # From here on the camera decides: keep up, or go and look.
            self._follower.remember(self._people)
            self._set(State.FOLLOWING, "following")
            return [Say("Carrying on.")]
        if self._whole_building:
            return [Say("Carrying on."), self._explore("")]
        known = self._lookup(self._place)
        return [Say("Carrying on."), self._navigate(known) if known else self._explore(self._place)]

    def describe(self) -> str:
        if self._follower:
            return self._describe_following(self._follower)
        goal = "home" if self._place == HOME else self._place
        match self.state:
            case State.NAVIGATING:
                left = f", about {math.ceil(self.distance)} metres to go" if self.distance else ""
                return f"I'm on my way {'' if goal == 'home' else 'to '}{goal}{left}."
            case State.EXPLORING:
                return f"I'm looking for {goal}." if goal else "I'm exploring the building."
            case State.PAUSED:
                return (
                    f"I'm paused. I was heading for {goal}."
                    if goal
                    else ("I'm paused in the middle of exploring.")
                )
            case State.SUCCEEDED:
                return f"I'm done. I'm at {goal}." if goal else "I've finished exploring."
            case State.FAILED:
                if goal:
                    return f"I couldn't reach {goal}."
                if self._whole_building:
                    return "I couldn't finish exploring."
                return "I'm not following anybody any more."
        return "I'm waiting for you."

    def _list_places(self) -> str:
        names = sorted(p.name for p in self._places.values() if p.name != HOME)
        if not names:
            return "I don't know any places yet."
        return f"I know {spoken_list(names)}."

    # -- world ----------------------------------------------------------------------------------

    def on_places(self, places: Sequence[Place]) -> list[Effect]:
        self._places = {p.name.lower(): p for p in places}
        fresh = [p.name for p in places if p.source == TAG and p.name not in self._announced]
        self._announced.update(fresh)

        target = self._lookup(self._place) if self._place else None
        if self.state == State.EXPLORING and target:
            preempt = self._abandon()
            others = [name for name in fresh if name != target.name]
            said = [Say(f"I also found {spoken_list(others)}.")] if others else []
            return [
                *preempt,
                Say(f"Found {target.name}. Heading there now."),
                *said,
                self._navigate(target),
            ]

        effects: list[Effect] = [Say(f"I found {spoken_list(fresh)}.")] if fresh else []
        if self.state == State.NAVIGATING and target and self._target:
            moved = math.hypot(target.x - self._target.x, target.y - self._target.y)
            if moved > self._replan_distance:  # SLAM or a better view corrected the place
                effects.append(self._navigate(target))
        return effects

    def on_distance(self, token: int, distance: float) -> None:
        if token == self._token:
            self.distance = distance

    def on_navigate_done(self, token: int, outcome: Outcome) -> list[Effect]:
        if token != self._token or self.state != State.NAVIGATING:
            return []
        if outcome is Outcome.SUCCEEDED:
            self._set(State.SUCCEEDED, "arrived")
            if self._place == HOME:
                return [Say("I'm back where I started.")]
            return [Say(f"I've arrived at {self._place}.")]
        if outcome is Outcome.CANCELED:
            # Somebody else took over navigation (the console, say): do not fight them.
            self._set(State.IDLE, "navigation cancelled elsewhere")
            return []
        self._failures += 1
        if self._failures <= self._retries and self._target:
            return [Say("I hit a snag. Trying again."), self._navigate(self._target)]
        self._set(State.FAILED, "navigation failed")
        goal = "home" if self._place == HOME else f"to {self._place}"
        return [Say(f"Sorry, I can't get {goal}. The way seems to be blocked.")]

    def on_explore_done(self, token: int, outcome: Outcome, complete: bool = False) -> list[Effect]:
        if token != self._token or self.state != State.EXPLORING:
            return []
        if outcome is Outcome.CANCELED:
            self._set(State.IDLE, "exploration cancelled elsewhere")
            return []
        if outcome is Outcome.FAILED:
            self._failures += 1
            if self._failures <= self._retries:
                return [self._explore(self._place)]
            self._set(State.FAILED, "exploration failed")
            return [Say("Sorry, something went wrong and I can't explore right now.")]
        if self._whole_building:
            self._set(State.SUCCEEDED, "explored")
            return [Say("I've finished exploring.")]
        if known := self._lookup(self._place):
            return [Say(f"Found {known.name}. Heading there now."), self._navigate(known)]
        if not complete:
            return []  # The explorer saw the place first; on_places() is about to.
        self._set(State.FAILED, "place not found")
        return [Say(f"I looked everywhere I could reach, but I didn't find {self._place}.")]

    def on_saved(self, name: str, success: bool) -> list[Effect]:
        if success:
            return [Say(f"Got it. This is {name}.")]
        return [Say(f"Sorry, I couldn't save {name}.")]

    # -- following ------------------------------------------------------------------------------

    def _follow(self) -> list[Effect]:
        choice = following.in_view(self._people, self._robot) if self._robot else []
        if not choice:
            return [Say("I don't see anybody in front of me.")]
        where = following.whereabouts(choice[0], self._robot)
        if self.state == State.FOLLOWING and self.person == choice[0].id:
            return [Say(f"I'm already following the person {where}.")]
        preempt = self._abandon()
        self._place, self._whole_building = "", False
        self._follower = following.Follower(choice[0], self._next_token)
        self._set(State.FOLLOWING, "following")
        whom = "the nearest person" if len(choice) > 1 else "the person"
        return [*preempt, Say(f"Following {whom} {where}.")]

    def on_people(
        self, people: Sequence[following.Person], robot: following.Robot, now: float
    ) -> list[Effect]:
        self._people, self._robot, self._people_at = people, robot, now
        if not self._follower:
            return []
        if self.state != State.FOLLOWING:
            self._follower.remember(people)
            return []
        return self._followed(self._follower.on_people(people, robot, now))

    def on_watch(self, now: float) -> list[Effect]:
        """Called regularly: when the camera falls silent, nobody is in view any more."""
        if now - self._people_at > following.BLIND_AFTER:
            self._people = ()
        if self.state != State.FOLLOWING:
            return []
        return self._followed(self._follower.watch(now))

    def on_follow_done(self, token: int, outcome: Outcome) -> list[Effect]:
        if token != self._token or self.state != State.FOLLOWING:
            return []
        if outcome is Outcome.CANCELED:
            self._follower = None
            self._set(State.IDLE, "following cancelled elsewhere")
            return []
        return self._followed(self._follower.on_done(outcome is Outcome.SUCCEEDED))

    def _followed(self, happened: list) -> list[Effect]:
        """Puts what the follower reports into words and states."""
        effects: list[Effect] = []
        for item in happened:
            match item:
                case following.Halt():
                    effects.append(Cancel())
                case News.LOST:
                    effects.append(Say("I've lost sight of the person. I'll go and look."))
                case News.FOUND:
                    effects.append(Say("There you are. Following again."))
                case News.MAYBE_FOUND:
                    where = following.whereabouts(self._follower.person, self._robot)
                    effects.append(
                        Say(f"I think I found the person again, {where}. Say stop if I'm wrong.")
                    )
                case News.GAVE_UP | News.BLOCKED | News.BLIND:
                    self._follower = None
                    self._set(State.FAILED, NO_LONGER[item][0])
                    return [*effects, Say(NO_LONGER[item][1])]
                case _:
                    effects.append(item)
        self.distance = self._follower.distance
        self.detail = "looking for the person" if self._follower.searching else "following"
        return effects

    def _describe_following(self, follower: following.Follower) -> str:
        if self.state == State.PAUSED:
            return "I'm paused. I was following somebody."
        if follower.searching:
            return "I'm looking for the person I was following."
        return f"I'm following the person {following.whereabouts(follower.person, self._robot)}."

    # -- helpers --------------------------------------------------------------------------------

    def _set(self, state: State, detail: str) -> None:
        self.state, self.detail = state, detail
        if state not in ACTIVE:
            self.distance = 0.0

    def _next_token(self) -> int:
        self._token += 1
        return self._token

    def _abandon(self) -> list[Effect]:
        """Invalidates the running goal, if any."""
        self._token += 1
        self._failures = 0
        self._target = None
        return [Cancel()] if self.state in ACTIVE else []

    def _navigate(self, place: Place) -> Navigate:
        self._token += 1
        self._target = place
        self.distance = 0.0
        self._set(State.NAVIGATING, f"going to {place.name}")
        return Navigate(self._token, place)

    def _explore(self, until_place: str) -> Explore:
        self._token += 1
        self.distance = 0.0
        self._set(State.EXPLORING, f"looking for {until_place}" if until_place else "exploring")
        return Explore(self._token, until_place)
