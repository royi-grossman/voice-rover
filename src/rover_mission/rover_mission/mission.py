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
    CHARGE = 10


class State(IntEnum):
    """Mirrors ``rover_interfaces/msg/MissionStatus``."""

    IDLE = 0
    NAVIGATING = 1
    EXPLORING = 2
    PAUSED = 3
    SUCCEEDED = 4
    FAILED = 5
    DOCKING = 6
    CHARGING = 7
    UNDOCKING = 8


class Outcome(Enum):
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELED = "canceled"


HOME = "home"
STATION = "charging station"
ACTIVE = (State.NAVIGATING, State.EXPLORING, State.DOCKING, State.UNDOCKING)
FULL = 0.995  # of the battery's capacity
RECOVERED = 0.1  # above the low limit, before the next warning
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
class Dock:
    """Drive to the charging dock and onto it."""

    token: int
    pose: Place


@dataclass(frozen=True)
class Undock:
    token: int


@dataclass(frozen=True)
class Cancel:
    """Cancel every goal that is running or on its way.

    With `everything`, also goals that somebody else sent.
    """

    everything: bool = False


@dataclass(frozen=True)
class SaveHere:
    name: str


Effect = Say | Navigate | Explore | Dock | Undock | Cancel | SaveHere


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
        battery_low: float = 0.2,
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
        # The task is "go to _place", "explore everything" when _whole_building is set, or "go to
        # _place and charge" when _charge is set.
        self._place = ""
        self._whole_building = False
        self._charge = False
        self._dock: Place | None = None
        self._level: float | None = None  # of the battery, 0 to 1
        self._on_charger = False
        self._battery_low = battery_low
        self._low = False
        # Charging is due once the battery is low: at once, or when the task is finished if a person
        # gave it knowing that. After "stop" the robot does not set off by itself.
        self._charge_due = False
        self._finish_first = False
        self._stopped = False
        self._interrupted: tuple[str, bool] | None = None  # the task that charging put off
        self._losses = 0  # of the charger, since charging was asked for or became due
        self._target: Place | None = None
        self._token = 0
        self._failures = 0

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
            case Action.PAUSE:
                return self._pause()
            case Action.RESUME:
                return self._resume()
            case Action.CHARGE:
                return self._go_charge()
            case Action.REMEMBER:
                return [SaveHere(place)] if place else [Say("What should I call this place?")]
            case Action.STATUS:
                return [Say(self.describe())]
            case Action.LIST_PLACES:
                return [Say(self._list_places())]
        raise AssertionError(f"unhandled action {action}")

    def _stop(self) -> list[Effect]:
        self._abandon()
        self._assign("")
        self._charge_due, self._stopped, self._interrupted = False, True, None
        self._set(State.IDLE, "stopped")
        return [Cancel(everything=True), Say("Stopping.")]

    def _go(self, name: str) -> list[Effect]:
        known = self._lookup(name)
        if known is None and name == HOME:
            return [Say("I don't know where I started yet.")]
        if known is None and self._signs and name.lower() not in self._signs:
            # Only signs can be found by looking: whatever we were doing goes on.
            return [Say(f"I don't know a place called {name}.")]
        if name.lower() == STATION and self._on_charger and self.state != State.UNDOCKING:
            return [Say("I'm already there, on the charger.")]
        preempt = self._abandon()
        self._order(known.name if known else name)
        if known:
            opening = "Heading home." if name == HOME else f"Heading to {known.name}."
        else:
            opening = f"I haven't seen {name} yet. I'll look for it."
        return [*preempt, Say(opening), self._proceed()]

    def _explore_building(self) -> list[Effect]:
        if self.state == State.EXPLORING and self._whole_building:
            return [Say("I'm already exploring.")]
        preempt = self._abandon()
        self._order("", whole_building=True)
        return [*preempt, Say("Okay, exploring."), self._proceed()]

    def _go_charge(self) -> list[Effect]:
        if self.state == State.DOCKING:
            return [Say("I'm already on it.")]
        if (
            not self._on_charger
            and self._dock is None
            and self._signs
            and STATION not in self._signs
        ):
            return [Say("I don't know of a charging station.")]
        preempt = self._abandon()
        self._order(STATION, charge=True)
        if self.state == State.UNDOCKING:
            self._on_charger = False  # about to be: it is stopped beside the plate at best
        if self._on_charger:
            self._set(State.CHARGING, "on the charger")
            return [*preempt, Say("I'm already on the charger.")]
        if self._dock:
            opening = "Going to charge."
        else:
            opening = "I haven't seen the charging station yet. I'll look for it."
        return [*preempt, Say(opening), self._proceed()]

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
        if self.state in (State.CHARGING, State.FAILED) and self._interrupted:
            self._order(*self._interrupted)
            return [Say("Carrying on."), self._proceed()]
        if self.state == State.PAUSED and self._has_to_charge():
            return self._charge_now()
        if self.state != State.PAUSED:
            return [Say("There's nothing to resume.")]
        self._failures = 0
        return [Say("Carrying on."), self._proceed()]

    def describe(self) -> str:
        battery = ""
        if self._level is not None:
            battery = f" My battery is at {int(self._level * 100)} percent."
        return self._describe_task() + battery

    def _describe_task(self) -> str:
        goal = "home" if self._place == HOME else self._place
        match self.state:
            case State.NAVIGATING:
                left = f", about {math.ceil(self.distance)} metres to go" if self.distance else ""
                return f"I'm on my way {'' if goal == 'home' else 'to '}{goal}{left}."
            case State.DOCKING:
                return "I'm on my way to the charger."
            case State.CHARGING:
                return "I'm charging."
            case State.UNDOCKING:
                return "I'm leaving the charger."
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
        if self.state == State.EXPLORING and target and not self._charge:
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

    def on_dock(self, pose: Place) -> list[Effect]:
        """Where the robot has to stand to charge became known, or was corrected."""
        self._dock = pose
        if not self._charge:
            return []
        if self.state == State.EXPLORING:
            self._announced.add(STATION)
            preempt = self._abandon()
            return [*preempt, Say("Found the charging station. Going to charge."), self._proceed()]
        if self.state == State.DOCKING and self._target:
            sent = self._target
            if math.hypot(pose.x - sent.x, pose.y - sent.y) > self._replan_distance:
                return [*self._abandon(), self._proceed()]
        return []

    def on_battery(self, level: float, charging: bool) -> list[Effect]:
        lost = self._on_charger and not charging
        was_low = self._low
        self._level, self._on_charger = level, charging
        if level <= self._battery_low:
            self._low = True
        elif level >= self._battery_low + RECOVERED:
            self._low = self._charge_due = False

        if self.state == State.CHARGING:
            if lost:
                return self._charger_lost()
            return self._charged() if level >= FULL else []
        if charging:
            return []
        if self._low and not was_low:
            return self._warn()
        if self._has_to_charge() and self.state != State.PAUSED and not self._stopped:
            return self._charge_now()
        return []

    def on_battery_lost(self) -> list[Effect]:
        """The battery has stopped reporting. What it said last is no reason to do anything."""
        if self._level is None:
            return []
        self._level = None
        self._low = self._charge_due = False  # if it is still low when it is back, that is news
        return [Say("I can't read my battery any more.")]

    def _charger_lost(self) -> list[Effect]:
        self._losses += 1
        self._failures = 0
        if self._dock and self._losses <= self._retries:
            return [Say("I've lost contact with the charger. Trying again."), self._proceed()]
        self._set(State.FAILED, "lost the charger")
        return [Say(f"Sorry, I keep losing contact with the charger.{self._offer()}")]

    def _offer(self) -> str:
        """How to go on with the task that charging put off, if there is one."""
        if not self._interrupted:
            return ""
        place, _ = self._interrupted
        goal = f"go on to {place}" if place else "go on exploring"
        return f" Tell me to carry on and I'll {goal}."

    def _charged(self) -> list[Effect]:
        if not self._interrupted:
            self._set(State.SUCCEEDED, "charged")
            return [Say("I'm fully charged.")]
        offer = self._offer()
        self._assign(*self._interrupted)
        self._interrupted = None
        self._set(State.PAUSED, "charged")
        return [Say(f"I'm fully charged.{offer}")]

    def _warn(self) -> list[Effect]:
        warning = self._low_battery()
        if self._charge and self.state in ACTIVE:
            return [Say(warning)]
        self._charge_due, self._finish_first = True, False
        if self._dock is None:
            return [Say(f"{warning} I don't know where the charging station is yet.")]
        if self._stopped or self.state == State.PAUSED:
            return [Say(f"{warning} I'll stay here until you tell me to charge.")]
        return self._charge_now()

    def _low_battery(self) -> str:
        return f"My battery is low, at {int((self._level or 0.0) * 100)} percent."

    def _has_to_charge(self) -> bool:
        busy = self._finish_first and self.state in (*ACTIVE, State.PAUSED)
        return self._charge_due and self._dock is not None and not busy

    def _charge_now(self) -> list[Effect]:
        """Puts the task off, if there is one, and goes to charge without being told."""
        task = (self._place, self._whole_building)
        unfinished = self.state in (*ACTIVE, State.PAUSED) and not self._charge
        preempt = self._abandon()
        self._assign(STATION, charge=True)
        self._charge_due, self._losses = False, 0
        self._interrupted = task if unfinished else None
        return [*preempt, Say(f"{self._low_battery()} Going to charge."), self._proceed()]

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

    def on_dock_done(self, token: int, outcome: Outcome) -> list[Effect]:
        if token != self._token or self.state != State.DOCKING:
            return []
        if outcome is Outcome.CANCELED:
            self._set(State.IDLE, "docking cancelled elsewhere")
            return []
        if outcome is Outcome.SUCCEEDED:
            self._set(State.CHARGING, "charging")
            return [Say("I'm on the charger.")]
        self._failures += 1
        if self._failures <= self._retries:
            return [Say("That didn't work. Trying again."), self._proceed()]
        self._set(State.FAILED, "docking failed")
        return [Say(f"Sorry, I can't get onto the charger.{self._offer()}")]

    def on_undock_done(self, token: int, outcome: Outcome) -> list[Effect]:
        if token != self._token or self.state != State.UNDOCKING:
            return []
        if outcome is Outcome.CANCELED:
            self._set(State.IDLE, "undocking cancelled elsewhere")
            return []
        if outcome is Outcome.SUCCEEDED:
            self._on_charger = False
        if not self._on_charger:  # Off is off, whatever became of the last centimetres.
            self._failures = 0
            return [self._proceed()]
        self._failures += 1
        if self._failures <= self._retries:
            return [self._proceed()]
        self._set(State.FAILED, "undocking failed")
        return [Say("Sorry, I can't get off the charger. Something is in the way.")]

    def on_explore_done(self, token: int, outcome: Outcome, complete: bool = False) -> list[Effect]:
        if token != self._token or self.state != State.EXPLORING:
            return []
        if outcome is Outcome.CANCELED:
            self._set(State.IDLE, "exploration cancelled elsewhere")
            return []
        if outcome is Outcome.FAILED:
            self._failures += 1
            if self._failures <= self._retries:
                return [self._proceed()]
            self._set(State.FAILED, "exploration failed")
            return [Say("Sorry, something went wrong and I can't explore right now.")]
        if self._whole_building:
            self._set(State.SUCCEEDED, "explored")
            return [Say("I've finished exploring.")]
        if self._charge:
            self._set(State.FAILED, "charging station not found")
            return [Say("I looked everywhere I could reach, but I didn't find a charging station.")]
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

    # -- helpers --------------------------------------------------------------------------------

    def _set(self, state: State, detail: str) -> None:
        self.state, self.detail = state, detail
        if state not in ACTIVE:
            self.distance = 0.0

    def _abandon(self) -> list[Effect]:
        """Invalidates the running goal, if any."""
        self._token += 1
        self._failures = 0
        self._target = None
        return [Cancel()] if self.state in ACTIVE else []

    def _order(self, place: str, whole_building: bool = False, charge: bool = False) -> None:
        """A task given by a person, who has the last word: a low battery has to wait for it."""
        self._assign(place, whole_building, charge)
        self._stopped, self._interrupted, self._losses = False, None, 0
        self._charge_due, self._finish_first = self._low and not charge, True

    def _assign(self, place: str, whole_building: bool = False, charge: bool = False) -> None:
        self._place, self._whole_building, self._charge = place, whole_building, charge

    def _proceed(self) -> Effect:
        """The next goal towards the task. Off the charger comes before everything else."""
        if self._on_charger:
            self._token += 1
            self._set(State.UNDOCKING, "leaving the charger")
            return Undock(self._token)
        if self._charge and self._dock:
            self._token += 1
            self._target = self._dock
            self._set(State.DOCKING, "going to charge")
            return Dock(self._token, self._dock)
        if self._whole_building or self._charge:
            # A place saved under the station's name would end a search for it without a sign.
            return self._explore("")
        known = self._lookup(self._place)
        return self._navigate(known) if known else self._explore(self._place)

    def _navigate(self, place: Place) -> Navigate:
        self._token += 1
        self._target = place
        self.distance = 0.0
        self._set(State.NAVIGATING, f"going to {place.name}")
        return Navigate(self._token, place)

    def _explore(self, until_place: str) -> Explore:
        self._token += 1
        self.distance = 0.0
        goal = until_place or (self._place if self._charge else "")
        self._set(State.EXPLORING, f"looking for {goal}" if goal else "exploring")
        return Explore(self._token, until_place)
