"""What the robot does about commands, results and discoveries. No ROS in here.

Every event method returns the effects the caller has to carry out, in order. Goals carry a token;
a result with an old token belongs to something already abandoned and is ignored.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum, IntEnum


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
    PATROL = 10


class State(IntEnum):
    """Mirrors ``rover_interfaces/msg/MissionStatus``."""

    IDLE = 0
    NAVIGATING = 1
    EXPLORING = 2
    PAUSED = 3
    SUCCEEDED = 4
    FAILED = 5


class Outcome(Enum):
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELED = "canceled"


HOME = "home"
ACTIVE = (State.NAVIGATING, State.EXPLORING)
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


Effect = Say | Navigate | Explore | Cancel | SaveHere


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
        # On a tour, the stops after _place. On a patrol each one goes to the back once visited.
        self._ahead: list[str] = []
        self._patrol = False
        self._skipped: set[str] = set()
        self._target: Place | None = None
        self._token = 0
        self._failures = 0

    @property
    def place(self) -> str:
        return self._place

    @property
    def remaining(self) -> tuple[str, ...]:
        return tuple(self._ahead)

    def _lookup(self, name: str) -> Place | None:
        return self._places.get(name.lower())

    # -- commands -------------------------------------------------------------------------------

    def on_command(
        self, action: int, place: str = "", confidence: float = 1.0, stops: Sequence[str] = ()
    ) -> list[Effect]:
        """`stops`: every place in order when the command names several; `place` alone otherwise."""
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
        stops = [name.strip() for name in stops if name.strip()] or ([place] if place else [])
        match Action(action):
            case Action.GO_TO:
                return self._go(stops) if stops else [Say("Where should I go?")]
            case Action.PATROL:
                return self._start_patrol(stops)
            case Action.RETURN_HOME:
                return self._go([HOME])
            case Action.EXPLORE:
                return self._explore_building()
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
        self._place, self._whole_building = "", False
        self._set(State.IDLE, "stopped")  # which also forgets the stops ahead
        return [Cancel(everything=True), Say("Stopping.")]

    def _go(self, names: Sequence[str], patrol: bool = False) -> list[Effect]:
        """Visits the places in order, for a patrol over and over."""
        stops: list[str] = []
        for name in names:
            known = self._lookup(name)
            if known is None and name == HOME:
                return [Say("I don't know where I started yet.")]
            if known is None and self._signs and name.lower() not in self._signs:
                # Only signs can be found by looking: whatever we were doing goes on.
                return [Say(f"I don't know a place called {name}.")]
            name = known.name if known else name
            if stops[-1:] != [name]:
                stops.append(name)
        if patrol and stops[0] == stops[-1]:
            stops.pop()  # the round closes by itself
        if patrol and len(set(stops)) < 2:
            return [Say("I need at least two places to patrol.")]
        preempt = self._abandon()
        self._whole_building = False
        self._ahead, self._patrol, self._skipped = stops[1:], patrol, set()
        plan = []
        if patrol:
            plan = [Say(f"Patrolling {spoken_list(stops)}.")]
        elif self._ahead:
            plan = [Say(f"Okay, {', then '.join(stops)}.")]
        return [*preempt, *plan, *self._set_off(stops[0])]

    def _start_patrol(self, stops: Sequence[str]) -> list[Effect]:
        if stops:
            return self._go(stops, patrol=True)
        areas = sorted(p.name for p in self._places.values() if p.name.lower().startswith("area "))
        if len(areas) < 2:
            return [Say("I don't know enough areas to patrol yet. Ask me to explore first.")]
        return self._go(areas, patrol=True)

    def _set_off(self, name: str) -> list[Effect]:
        known = self._lookup(name)
        self._place = known.name if known else name
        if known:
            opening = "Heading home." if name == HOME else f"Heading to {known.name}."
            return [Say(opening), self._navigate(known)]
        return [Say(f"I haven't seen {name} yet. I'll look for it."), self._explore(name)]

    def _next_stop(self) -> list[Effect]:
        """Leaves a visited stop for the next one, if there is one."""
        if not self._ahead:
            return []
        if self._patrol:
            self._ahead.append(self._place)
        self._skipped.discard(self._place)
        return self._move_on()

    def _skip(self, why: str, lost: bool = False) -> list[Effect]:
        """Gives up on the current stop, and on the whole task if nothing is left to do.

        A patrol tries a blocked stop again on its next round, but not one that is `lost`: looked
        for everywhere. It ends when fewer than two stops can be reached.
        """
        self._skipped.add(self._place)
        if self._patrol:
            if not lost:
                self._ahead.append(self._place)
            if len(set(self._ahead) - self._skipped) < 2:
                self._set(State.FAILED, why)
                return [Say("That leaves too few places to patrol.")]
        if not self._ahead:
            self._set(State.FAILED, why)
            return []
        skipped = "home" if self._place == HOME else self._place
        return [Say(f"I'm skipping {skipped}."), *self._move_on()]

    def _move_on(self) -> list[Effect]:
        self._failures = 0
        return self._set_off(self._ahead.pop(0))

    def _explore_building(self) -> list[Effect]:
        if self.state == State.EXPLORING and self._whole_building:
            return [Say("I'm already exploring.")]
        preempt = self._abandon()
        self._place, self._whole_building = "", True
        self._ahead, self._patrol = [], False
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
        if self._whole_building:
            return [Say("Carrying on."), self._explore("")]
        known = self._lookup(self._place)
        return [Say("Carrying on."), self._navigate(known) if known else self._explore(self._place)]

    def describe(self) -> str:
        if not self._ahead:
            return self._describe_goal()
        again = ", and round again" if self._patrol else ""
        return f"{self._describe_goal()} After that, {spoken_list(self._ahead)}{again}."

    def _describe_goal(self) -> str:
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
                return f"I couldn't reach {goal}." if goal else "I couldn't finish exploring."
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
            home = self._place == HOME
            said = Say("I'm back where I started." if home else f"I've arrived at {self._place}.")
            if onwards := self._next_stop():
                return [said, *onwards]
            missed = f", skipped {spoken_list(sorted(self._skipped))}" if self._skipped else ""
            self._set(State.SUCCEEDED, f"arrived{missed}")
            return [said]
        if outcome is Outcome.CANCELED:
            # Somebody else took over navigation (the console, say): do not fight them.
            self._set(State.IDLE, "navigation cancelled elsewhere")
            return []
        self._failures += 1
        if self._failures <= self._retries and self._target:
            return [Say("I hit a snag. Trying again."), self._navigate(self._target)]
        goal = "home" if self._place == HOME else f"to {self._place}"
        said = Say(f"Sorry, I can't get {goal}. The way seems to be blocked.")
        return [said, *self._skip("navigation failed")]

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
            said = Say("Sorry, something went wrong and I can't explore right now.")
            return [said, *self._skip("exploration failed")]
        if self._whole_building:
            self._set(State.SUCCEEDED, "explored")
            return [Say("I've finished exploring.")]
        if known := self._lookup(self._place):
            return [Say(f"Found {known.name}. Heading there now."), self._navigate(known)]
        if not complete:
            return []  # The explorer saw the place first; on_places() is about to.
        said = Say(f"I looked everywhere I could reach, but I didn't find {self._place}.")
        return [said, *self._skip("place not found", lost=True)]

    def on_saved(self, name: str, success: bool) -> list[Effect]:
        if success:
            return [Say(f"Got it. This is {name}.")]
        return [Say(f"Sorry, I couldn't save {name}.")]

    # -- helpers --------------------------------------------------------------------------------

    def _set(self, state: State, detail: str) -> None:
        self.state, self.detail = state, detail
        if state not in ACTIVE:
            self.distance = 0.0
            if state != State.PAUSED:
                self._ahead, self._patrol = [], False

    def _abandon(self) -> list[Effect]:
        """Invalidates the running goal, if any."""
        self._token += 1
        self._failures = 0
        self._target = None
        return [Cancel()] if self.state in ACTIVE else []

    def _mode(self) -> str:
        return "on patrol, " if self._patrol else ""

    def _navigate(self, place: Place) -> Navigate:
        self._token += 1
        self._target = place
        self.distance = 0.0
        self._set(State.NAVIGATING, f"{self._mode()}going to {place.name}")
        return Navigate(self._token, place)

    def _explore(self, until_place: str) -> Explore:
        self._token += 1
        self.distance = 0.0
        what = f"looking for {until_place}" if until_place else "exploring"
        self._set(State.EXPLORING, f"{self._mode()}{what}")
        return Explore(self._token, until_place)
