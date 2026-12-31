"""What the robot does about commands, results and discoveries. No ROS in here.

Every event method returns the effects the caller has to carry out, in order. Goals carry a token;
a result with an old token belongs to something already abandoned and is ignored.
"""

from __future__ import annotations

import math
import re
from collections.abc import Sequence
from dataclasses import dataclass, replace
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
    PATROL = 10
    CHARGE = 11
    FOLLOW = 12
    WHERE = 13
    SCHEDULE = 14
    SWEEP = 16
    DELIVER = 20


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
    FOLLOWING = 9
    HANDLING = 20


ALL = "all"  # the item of an order for all the boxes on the table
NEXT = "next box"  # any of them, until the arm says which one it took


class Advice(IntEnum):
    """Mirrors the result of ``rover_interfaces/action/HandleBox``."""

    GIVE_UP = 0
    LOOK_AGAIN = 1
    LOOK_ELSEWHERE = 2
    GO_THERE = 3
    GO_CLOSER = 4
    EMPTY = 5


class Outcome(Enum):
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELED = "canceled"


HOME = "home"
STATION = "charging station"
ACTIVE = (
    State.NAVIGATING,
    State.EXPLORING,
    State.DOCKING,
    State.UNDOCKING,
    State.FOLLOWING,
    State.HANDLING,
)
PICKUP = "pick-up table"  # what the sign on the table with the boxes says
RETRIES = 2  # for one box, however it was missed or lost
NEAR = 0.5  # m of path left: close enough for the arm
IN_SIGHT = 1.8  # m from the table's sign: the arm looks from here before Nav2 drives anywhere
FULL = 0.995  # of the battery's capacity
DRIVING = (  # commands that need Nav2
    Action.GO_TO,
    Action.EXPLORE,
    Action.RESUME,
    Action.RETURN_HOME,
    Action.PATROL,
    Action.CHARGE,
    Action.FOLLOW,
    Action.SWEEP,
    Action.DELIVER,
)
ANSWER_TIME = 10.0  # s in which a "yes" still belongs to the question
YES = re.compile(r"(yes|yeah|yep)( please| go| do| do it| go ahead| go there)?|ja( bitte)?")
NO_VERB = 0.75  # below this confidence the parser heard a place, and no verb with it
OWN_QUESTION = ("did you mean", "meintest du")  # how it begins, should the robot hear itself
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
    sign: float = 0.0  # m straight ahead to the sign, 0 if there is none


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
class Handle:
    """Let the arm pick `item` up at `place`, or put down what it holds: there, or right here.

    Without an `item` it picks any box from the table. Picking `here` means looking around the
    robot, for a box that was lost on the way.
    """

    token: int
    pick: bool
    item: str = ""
    place: Place | None = None
    here: bool = False
    last: bool = False  # there will be no other try


@dataclass(frozen=True)
class Cancel:
    """Cancel every goal that is running or on its way.

    With `everything`, also goals that somebody else sent.
    """

    everything: bool = False


@dataclass(frozen=True)
class SaveHere:
    name: str


@dataclass(frozen=True)
class Task:
    """Go to `place` and then to the stops `ahead`, or explore everything.

    With an `item` it is a delivery: `place` is the table until the arm holds the box, then `to`.
    `every`: one box after the other, until the table stays empty. `brought`: so many are there.
    """

    place: str = ""
    whole_building: bool = False
    ahead: tuple[str, ...] = ()
    patrol: bool = False
    skipped: frozenset[str] = frozenset()
    item: str = ""
    to: str = ""
    every: bool = False
    brought: int = 0


Following = following.Chase | following.MoveGoal | following.DriveTo | following.Turn
Effect = Say | Navigate | Explore | Dock | Undock | Handle | Cancel | SaveHere | Following


# Why following ended: for the status, and for the user.
NO_LONGER = {
    News.GAVE_UP: (
        "person lost",
        "I can't find the person any more, so I've stopped. Say follow me when I can see you.",
    ),
    News.BLOCKED: ("way blocked", "Sorry, I can't keep up. The way seems to be blocked."),
    News.BLIND: ("no camera", "I can't see anything any more, so I've stopped following."),
}


def plain(text: str) -> str:
    """What was said as lower-case words, without punctuation."""
    return " ".join(re.findall(r"[\w'’]+", text.lower()))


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
        self._signs = {name.lower(): name for name in signs}
        self.state = State.IDLE
        self.distance = 0.0
        self.detail = ""
        self.threshold = threshold
        self._retries = retries
        self._replan_distance = replan_distance
        self._places: dict[str, Place] = {}
        self._goods: dict[str, Place] = {}  # by the thing's name without a final "s"
        self._announced: set[str] = set()
        # The task is "go to _place", "explore everything" when _whole_building is set, or "go to
        # _place and charge" when _charge is set.
        self._place = ""
        self._whole_building = False
        self._charge = False
        # On a tour, the stops after _place. On a patrol each one goes to the back once visited.
        self._ahead: list[str] = []
        self._patrol = False
        self._skipped: set[str] = set()
        # On a delivery, the box and where it goes; nowhere means keep holding it.
        self._item = self._to = ""
        self._every, self._brought = False, 0  # all the boxes, and how many of them are there
        self._handling: bool | None = None  # what the arm is at: picking, putting down, nothing
        self._here = False  # pick around the robot, not from the table
        self._put = False  # told to put the box down where the robot is
        self._tries = 0  # used up, after the first
        self._to_the_end = (
            False  # to the sign, before the arm takes over: from afar it was not read
        )
        self._no_view = False  # the arm looked for the table from here and has to be taken there
        self.has_arm = False
        self.holding = ""
        self._dock: Place | None = None
        self._level: float | None = None  # of the battery, 0 to 1
        self._on_charger = False
        self._battery_low = battery_low
        self._low = False
        # Charging is due once the battery is low: at once, or when the task is finished if a person
        # gave it knowing that; a patrol never is, so there it is due at the next stop. After "stop"
        # the robot does not set off by itself.
        self._charge_due = False
        self._finish_first = False
        self._stopped = False
        self._interrupted: Task | None = None  # what charging put off
        self._wait_charged = False  # told to pause while charging: do not go on alone
        self._losses = 0  # of the charger, since charging was asked for or became due
        self._target: Place | None = None
        self._token = 0
        self._failures = 0
        self._can_drive = True
        self._blind = False  # a sensor the robot cannot drive without is silent
        self._held = False  # paused for that reason, to carry on by itself
        self.waits_for = ""  # another robot, at a narrow aisle
        self._lost = False  # the robot does not know where it is
        self._asked: tuple[str, float] | None = None  # "did you mean" this place, and when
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

    @property
    def remaining(self) -> tuple[str, ...]:
        return tuple(self._ahead)

    def _lookup(self, name: str) -> Place | None:
        name = name.lower()
        if name in self._places:
            return self._places[name]
        # A thing is asked for by its bare name, and spoken of as "the gloves".
        return self._goods.get(name.removeprefix("the ").removesuffix("s"))

    # -- commands -------------------------------------------------------------------------------

    def on_command(
        self,
        action: int,
        place: str = "",
        confidence: float = 1.0,
        stops: Sequence[str] = (),
        item: str = "",
        transcript: str = "",
        now: float = 0.0,
    ) -> list[Effect]:
        """`stops`: every place in order when the command names several; `place` alone otherwise.

        `transcript` and the time `now` (s) are for asking back when no order was understood.
        """
        words = plain(transcript)
        if action != Action.STOP and words.startswith(OWN_QUESTION):
            return []  # without echo cancellation the robot can hear itself: no order, no answer
        # Whatever comes next settles the question; only a clear yes in time turns it into an order.
        asked, self._asked = self._asked, None
        if asked and 0.0 <= now - asked[1] <= ANSWER_TIME:
            if action == Action.UNKNOWN and YES.fullmatch(words):
                action, place, confidence, stops = Action.GO_TO, asked[0], 1.0, ()
            elif action == Action.GO_TO and confidence < NO_VERB and place.strip():
                # Where there is a north corner, "no" is often heard as "north corner".
                return self._ask(place.strip(), now)
        # Stopping is never second-guessed.
        if action == Action.STOP:
            return self._stop()
        # The parser names what it will not drive to: an unknown place, or two it cannot split.
        if action == Action.UNKNOWN and place.strip():
            name = place.strip()
            goods = self._goods.get(name.lower().removesuffix("s"))
            stays = self._lost or self._blind
            if goods and confidence >= self.threshold and self._can_drive and not stays:
                return self._go([goods.name])
            if " or " in name:
                return [Say(f"Did you say {name}?")]
            return [Say(f"I don't know a place called {name}.")]
        if action == Action.UNKNOWN and "charge" in stops:
            return [
                Say("I can't put charging and other orders in one trip. One at a time, please.")
            ]
        if action == Action.UNKNOWN and (meant := self._only_place_in(words)):
            return self._ask(meant, now)
        if action == Action.UNKNOWN or confidence < self.threshold or action not in list(Action):
            return [Say("Sorry, I didn't catch that. Could you say it again?")]
        if action == Action.WHERE:
            return []  # the inventory answers
        if action == Action.SCHEDULE:
            return []  # rover_schedule keeps the time
        if self._lost and action in (*DRIVING, Action.FOLLOW, Action.DELIVER, Action.REMEMBER):
            return [Say("I don't know where I am at the moment, so I stay here.")]
        if self._blind and action in (*DRIVING, Action.FOLLOW, Action.DELIVER):
            return [Say("A sensor is missing, so I stay here until it is back.")]
        if action == Action.PAUSE:
            self._held = False  # the user's own pause: only the user ends it
        if action == Action.GO_TO and item == "best":
            return []  # rover_order puts the stops in order and sends the trip again
        if action in DRIVING and not self._can_drive:
            return [Say("I can't drive. My navigation has failed and has to be restarted.")]
        if action == Action.SWEEP:
            return self._make_way()  # rover_sweep drives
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
            case Action.FOLLOW:
                return self._follow()
            case Action.PAUSE:
                return self._pause()
            case Action.RESUME:
                return self._resume()
            case Action.CHARGE:
                return self._go_charge()
            case Action.DELIVER:
                return self._deliver(item.strip(), place)
            case Action.REMEMBER:
                return [SaveHere(place)] if place else [Say("What should I call this place?")]
            case Action.STATUS:
                return [Say(self.describe())]
            case Action.LIST_PLACES:
                return [Say(self._list_places())]
        raise AssertionError(f"unhandled action {action}")

    def _ask(self, place: str, now: float) -> list[Effect]:
        self._asked = place, now
        where = HOME if place == HOME else f"to {place}"
        return [Say(f"Did you mean I should go {where}?")]

    def _only_place_in(self, words: str) -> str:
        """The known place that `words` name, "" if there is none, several, or a "not"."""
        if re.search(r"\b(not|never|no|nicht|nie|kein\w*)\b|n['’]t\b", words):
            return ""
        found = set()
        names = {plain(p.name): p.name for p in self._places.values()}
        names = {plain(sign): sign for sign in self._signs.values()} | names
        # The longest first: "corner" is also in "coffee corner".
        for name in sorted(filter(None, names), key=len, reverse=True):
            words, times = re.subn(rf"\b{re.escape(name)}\b", "|", words)
            if times:
                found.add(names[name])
        return found.pop() if len(found) == 1 else ""

    def on_other_order(self) -> None:
        """What was said was for another robot: a "yes" after it is no answer to our question."""
        self._asked = None

    def on_lost(self, lost: bool) -> list[Effect]:
        """The localisation watch: with a wrong position no goal on the map means anything."""
        if lost == self._lost:
            return []
        self._lost = lost
        if not lost:
            return []
        self._held = False
        self._abandon()
        self._assign(Task())
        self._charge_due, self._stopped, self._interrupted = False, True, None
        self._set(State.IDLE, "lost")
        return [Cancel(everything=True)]

    def on_blind(self, blind: bool) -> list[Effect]:
        """The sensor watch: stand while blind, then carry on with what was interrupted."""
        if blind == self._blind:
            return []
        self._blind = blind
        if blind:
            if self.state not in ACTIVE:
                return []
            self._abandon()
            self._set(State.PAUSED, "sensor missing")
            self._held = True
            return [Cancel()]
        held, self._held = self._held, False
        return self._resume() if held and self.state == State.PAUSED else []

    def _make_way(self) -> list[Effect]:
        """Somebody else is to drive: drop the own task, and say nothing about it."""
        busy = self.state in (*ACTIVE, State.PAUSED)
        if not busy:
            return []
        self._abandon()
        self._assign(Task())
        self._charge_due, self._interrupted = False, None
        self._set(State.IDLE, "making way")
        return [Cancel()]

    def _stop(self) -> list[Effect]:
        self._abandon()
        self._assign(Task())
        self._charge_due, self._stopped, self._interrupted = False, True, None
        self._held = False
        self._set(State.IDLE, "stopped")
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
        plan = []
        if patrol:
            plan = [Say(f"Patrolling {spoken_list(stops)}.")]
        elif len(stops) > 1:
            plan = [Say(f"Okay, {', then '.join(stops)}.")]
        if stops[0].lower() == STATION and self._on_charger and self.state != State.UNDOCKING:
            if len(stops) == 1:
                return [Say("I'm already there, on the charger.")]
            here = stops.pop(0)
            if patrol:
                stops.append(here)
        preempt = self._abandon()
        self._order(Task(stops[0], ahead=tuple(stops[1:]), patrol=patrol))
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
        if self._sees_table():
            opening = f"Getting the {self._item}."
        elif known:
            opening = "Heading home." if name == HOME else f"Heading to {known.name}."
        else:
            opening = f"I haven't seen {name} yet. I'll look for it."
        return [Say(opening), self._proceed()]

    def _sees_table(self) -> bool:
        """To fetch a box, and already in front of the table: then the arm takes over at once."""
        table = self._lookup(self._place) if self._item and self._place == PICKUP else None
        if not table or not table.sign or not self._robot or self._no_view or self._on_charger:
            return False
        if self.holding == self._item:
            return False
        ahead = math.cos(table.yaw), math.sin(table.yaw)
        x = table.x + table.sign * ahead[0] - self._robot.x
        y = table.y + table.sign * ahead[1] - self._robot.y
        # Not from behind the sign: there the robot stands on the other side of a wall or a shelf.
        return math.hypot(x, y) < IN_SIGHT and x * ahead[0] + y * ahead[1] > 0.3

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
        name = self._ahead.pop(0)
        if self._patrol and self._charge_due and self._dock:
            self._place = name
            return self._put_off()
        return self._set_off(name)

    def _explore_building(self) -> list[Effect]:
        if self.state == State.EXPLORING and self._whole_building:
            return [Say("I'm already exploring.")]
        preempt = self._abandon()
        self._order(Task(whole_building=True))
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
        self._order(Task(STATION), charge=True)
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

    def _deliver(self, item: str, place: str) -> list[Effect]:
        """Without an item: put down here what the arm holds."""
        every = item == ALL
        if every:  # first the one it holds, if there is one
            item = self.holding or NEXT
        if not self.has_arm:
            return [Say("I don't have an arm for that.")]
        if not (item or self.holding):
            return [Say("I'm not holding anything.")]
        if item and self.holding and item != self.holding:
            return [Say(f"I'm still holding the {self.holding}. Tell me where to put it down.")]
        if place and not self._lookup(place) and self._signs and place.lower() not in self._signs:
            return [Say(f"I don't know a place called {place}.")]
        if every and not place:
            return [Say("Where should I take the boxes?")]
        preempt = self._abandon()
        if self.holding and not place:
            self._order(Task(item=self.holding))
            self._handling, self._put = False, True
            return [*preempt, Say("Putting it down."), self._proceed()]
        self._order(Task(PICKUP, item=item or self.holding, to=place, every=every))
        return [*preempt, *self._set_off(self._place)]

    def _pause(self) -> list[Effect]:
        if self.state == State.PAUSED:
            return [Say("I'm already paused.")]
        if self.state == State.CHARGING and self._interrupted:
            self._wait_charged = True
            return [Say("Okay, I'll stay here until you tell me to carry on.")]
        if self.state not in ACTIVE:
            return [Say("There's nothing to pause.")]
        self._abandon()
        self._set(State.PAUSED, "paused")
        return [Cancel(), Say("Pausing.")]

    def _resume(self) -> list[Effect]:
        if self.state in ACTIVE:
            return [Say("I'm already on it.")]
        if self.state in (State.CHARGING, State.FAILED) and self._interrupted:
            self._order(self._interrupted)
            return [Say("Carrying on."), self._proceed()]
        if self.state == State.PAUSED and self._has_to_charge():
            return self._charge_now()
        if self.state != State.PAUSED:
            return [Say("There's nothing to resume.")]
        self._failures = 0
        if self._follower:
            return [Say("Carrying on."), *self._keep_following()]
        return [Say("Carrying on."), self._proceed()]

    def describe(self) -> str:
        battery = ""
        if self._level is not None:
            battery = f" My battery is at {int(self._level * 100)} percent."
        return self._describe_task() + battery

    def _describe_task(self) -> str:
        if not self._ahead:
            return self._describe_goal()
        again = ", and round again" if self._patrol else ""
        return f"{self._describe_goal()} After that, {spoken_list(self._ahead)}{again}."

    def _describe_goal(self) -> str:
        if not self._can_drive:
            return "I can't drive. My navigation has failed and has to be restarted."
        if self._follower and self.state != State.UNDOCKING:
            return self._describe_following(self._follower)
        goal = "home" if self._place == HOME else self._place
        match self.state:
            case State.NAVIGATING:
                left = f", about {math.ceil(self.distance)} metres to go" if self.distance else ""
                return f"I'm on my way {'' if goal == 'home' else 'to '}{goal}{left}."
            case State.HANDLING:
                return f"I'm {'picking up' if self._handling else 'putting down'} the {self._item}."
            case State.DOCKING:
                return "I'm on my way to the charger."
            case State.CHARGING:
                after = " After that I'll go on with the patrol." if self._goes_on_alone() else ""
                return f"I'm charging.{after}"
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

    def on_goods(self, goods: Sequence[Place]) -> list[Effect]:
        """Where to stand to see the labelled goods, by their names: "go to the gloves"."""
        self._goods = {
            g.name.lower().removesuffix("s"): replace(g, name=f"the {g.name.lower()}")
            for g in goods
        }
        return []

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

    def on_navigation(self, works: bool) -> list[Effect]:
        """Nav2 has failed, or works again. The task is gone either way: what the robot was in the
        middle of may be hours old by the time somebody has restarted Nav2."""
        if works == self._can_drive:
            return []
        self._can_drive = works
        if works:
            if self.state == State.FAILED:
                self._set(State.IDLE, "ready")
            return [Say("My navigation works again.")]
        self._abandon()
        self._assign(Task())
        self._charge_due, self._stopped, self._interrupted = False, True, None
        if self.state != State.CHARGING:
            self._set(State.FAILED, "navigation failed")
        return [
            Cancel(everything=True),
            Say("My navigation has failed, so I can't drive any more. It has to be restarted."),
        ]

    def on_traffic(self, wait_for: str) -> list[Effect]:
        """With other robots about: whom to wait for before the next aisle, "" for nobody."""
        if self.state not in (State.NAVIGATING, State.EXPLORING):
            return []
        if wait_for and not self.waits_for:
            preempt = self._abandon()
            self._set(self.state, f"waiting for {wait_for}")
            self.waits_for = wait_for
            return [*preempt, Say(f"I'm waiting for {wait_for}.")]
        if self.waits_for and not wait_for:
            return [self._proceed()]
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
        task = self._interrupted
        goal = f"go on to {task.place}" if task.place else "go on exploring"
        if task.item:
            goal = f"go on with the {task.item}"
        if task.patrol:
            goal = "go on with the patrol"
        return f" Tell me to carry on and I'll {goal}."

    def _goes_on_alone(self) -> bool:
        """Whether the robot leaves the charger without being told once it is full."""
        return bool(self._interrupted and self._interrupted.patrol and not self._wait_charged)

    def _charged(self) -> list[Effect]:
        if not self._interrupted:
            self._set(State.SUCCEEDED, "charged")
            return [Say("I'm fully charged.")]
        task, offer, alone = self._interrupted, self._offer(), self._goes_on_alone()
        self._assign(task)
        self._interrupted = None
        if alone:
            self._failures = 0
            return [Say("I'm fully charged. Going on with the patrol."), self._proceed()]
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
        if self._box_first():
            return [Say(f"{warning} I'll finish with the {self._item} first, then charge.")]
        return self._charge_now()

    def _low_battery(self) -> str:
        return f"My battery is low, at {int((self._level or 0.0) * 100)} percent."

    def _has_to_charge(self) -> bool:
        busy = self._finish_first and self.state in (*ACTIVE, State.PAUSED) or self._box_first()
        return self._charge_due and self._dock is not None and not busy and not self._lost

    def _box_first(self) -> bool:
        """A box in the hand is put down before charging, also after a pause."""
        return bool(self._item) and (self.holding == self._item or self.state == State.HANDLING)

    def _charge_now(self) -> list[Effect]:
        """Drops what it is doing and goes to charge without being told."""
        preempt = self._abandon()
        return [*preempt, *self._put_off()]

    def _put_off(self) -> list[Effect]:
        """Goes to charge, and keeps the task, if there is one, for afterwards."""
        task = Task(
            self._place,
            self._whole_building,
            tuple(self._ahead),
            self._patrol,
            frozenset(self._skipped),
            self._item,
            self._to,
            self._every,
            self._brought,
        )
        followed = self._follower is not None  # and will be somewhere else once it is charged
        unfinished = self.state in (*ACTIVE, State.PAUSED) and not (self._charge or followed)
        self._assign(Task(STATION), charge=True)
        self._charge_due, self._losses, self._wait_charged = False, 0, False
        self._interrupted = task if unfinished else None
        # It goes on with a patrol by itself, so nobody should be surprised by that.
        after = ", then on with the patrol" if self._goes_on_alone() else ""
        after = ", so I've stopped following" if followed else after
        return [Say(f"{self._low_battery()} Going to charge{after}."), self._proceed()]

    def on_distance(self, token: int, distance: float) -> list[Effect]:
        if token != self._token:
            return []
        before, self.distance = self.distance, distance
        # The arm drives the last bit itself, and a box put down earlier may be in Nav2's way.
        near = 0.0 < distance < NEAR < before and not self._to_the_end
        if self._item and self.state == State.NAVIGATING and near:
            return [*self._abandon(), self._handle(pick=self.holding != self._item)]
        return []

    def on_arm(self, holding: str) -> list[Effect]:
        dropped = self.holding if not holding else ""
        self.has_arm, self.holding = True, holding
        if not dropped or self.state == State.HANDLING:
            return []
        if dropped != self._item:  # carried along on some other errand
            return [Say(f"I lost the {dropped}.")]
        if self.state == State.PAUSED:
            self._handling = self._here = True  # what to do when told to carry on
            return [Say(f"I lost the {dropped}.")]
        if self.state not in (State.NAVIGATING, State.EXPLORING, State.UNDOCKING):
            return []
        return [*self._abandon(), *self._try_again(f"I lost the {dropped}", here=True)]

    def _try_again(self, why: str, here: bool) -> list[Effect]:
        """The box was missed or lost: look for it `here` or on the table, but not for ever."""
        why = why[0].upper() + why[1:]
        if self._tries >= RETRIES:
            item = self._item
            self._set(State.FAILED, f"gave up on the {item}")
            return [Say(f"{why}. Sorry, I give up on the {item} after {RETRIES + 1} tries.")]
        self._tries += 1
        if here or self._place == PICKUP:
            self._here = here
            return [Say(f"{why}. Looking again."), self._handle(pick=True)]
        self._place, self._here, self._handling = PICKUP, False, None
        return [Say(f"{why}. I'll look on the table."), self._proceed()]

    def on_handle_done(
        self,
        token: int,
        outcome: Outcome,
        message: str = "",
        advice: int = 0,
        holds: str = "",
    ) -> list[Effect]:
        """`holds`: the box in the hand, if it was to pick any."""
        if token != self._token or self.state != State.HANDLING:
            return []
        item, place, picked, self._handling = self._item, self._to, self._handling, None
        if outcome is Outcome.CANCELED:
            self._set(State.IDLE, "handling cancelled elsewhere")
            return []
        if outcome is Outcome.FAILED and advice == Advice.EMPTY and self._every:
            return self._all_done()
        if outcome is Outcome.FAILED and advice == Advice.GO_CLOSER:
            known = self._lookup(place)
            if known and not self._to_the_end:
                self._to_the_end = True
                return [self._navigate(known)]
            advice = Advice.GIVE_UP
        if outcome is Outcome.FAILED and advice == Advice.GO_THERE:
            if picked and self._place == PICKUP and not self._no_view:
                self._no_view = True
                return [self._proceed()]
            advice = Advice.GIVE_UP
        if outcome is Outcome.FAILED and advice:
            around = self._here or not picked
            return self._try_again(message, here=around and advice != Advice.LOOK_ELSEWHERE)
        if outcome is Outcome.FAILED:
            self._set(State.FAILED, message or "handling failed")
            return [Say(f"Sorry, {message or 'my arm has a problem'}.")]
        if picked and item == NEXT:
            item = self._item = holds or self.holding
        if picked and place:
            self.holding = item
            known = self._lookup(place)
            self._place = known.name if known else place
            if known:
                onwards = f"I have the {item} and take it to {self._place}."
            else:
                onwards = f"I have the {item} and look for {place} now."
            return [Say(onwards), self._proceed()]
        if picked and self._put:  # it was lost while the arm put it down
            self.holding = item
            return [Say(f"I have the {item}. Putting it down."), self._handle(pick=False)]
        if picked:
            self._set(State.SUCCEEDED, f"holding the {item}")
            return [Say(f"I have the {item}. Where should I take it?")]
        self.holding = ""
        said = [Say(f"The {item} is {'at ' + place if place else 'on the floor'}.")]
        if message:
            said.append(Say(f"{message}."))
        if self._every:
            self._brought += 1
            self._item, self._place, self._tries = NEXT, PICKUP, 0
            self._here = self._to_the_end = self._no_view = False
            return [*said, self._proceed()]
        self._set(State.SUCCEEDED, f"delivered the {item}")
        return said

    def _all_done(self) -> list[Effect]:
        """The table stays empty."""
        place, count = self._to, self._brought
        self._set(State.SUCCEEDED, f"brought {count} boxes")
        if not count:
            return [Say("There is no box on the table.")]
        boxes = "1 box" if count == 1 else f"{count} boxes"
        return [Say(f"The table is empty. I took {boxes} to {place}.")]

    def on_navigate_done(self, token: int, outcome: Outcome) -> list[Effect]:
        if token != self._token or self.state != State.NAVIGATING:
            return []
        if outcome is Outcome.SUCCEEDED and self._item:
            return [self._handle(pick=self.holding != self._item)]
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
            return self._keep_following() if self._follower else [self._proceed()]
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
            said = Say("Sorry, something went wrong and I can't explore right now.")
            return [said, *self._skip("exploration failed")]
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
        said = Say(f"I looked everywhere I could reach, but I didn't find {self._place}.")
        return [said, *self._skip("place not found", lost=True)]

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
        if self.state in ACTIVE and self.person == choice[0].id:
            return [Say(f"I'm already following the person {where}.")]
        preempt = self._abandon()
        self._order(Task())
        self._follower = following.Follower(choice[0], self._next_token)
        whom = "the nearest person" if len(choice) > 1 else "the person"
        return [*preempt, Say(f"Following {whom} {where}."), *self._keep_following()]

    def _keep_following(self) -> list[Effect]:
        """From here on the camera decides: keep up, or go and look. Off the charger comes first."""
        if self._on_charger:
            return [self._proceed()]
        self._follower.remember(self._people)
        self._set(State.FOLLOWING, "following")
        return []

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
                case News.WAITING:
                    effects.append(Say("Somebody is standing between us. I'm waiting."))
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
                    self._set(State.FAILED, NO_LONGER[item][0])
                    return [*effects, Say(NO_LONGER[item][1])]
                case _:
                    effects.append(item)
        self.distance = self._follower.distance
        self.detail = (
            "looking for the person"
            if self._follower.searching
            else "waiting for somebody to pass"
            if self._follower.waiting
            else "following"
        )
        return effects

    def _describe_following(self, follower: following.Follower) -> str:
        if self.state == State.PAUSED:
            return "I'm paused. I was following somebody."
        if follower.searching:
            return "I'm looking for the person I was following."
        if follower.waiting:
            return "I'm waiting for somebody to step out of the way."
        return f"I'm following the person {following.whereabouts(follower.person, self._robot)}."

    # -- helpers --------------------------------------------------------------------------------

    def _set(self, state: State, detail: str) -> None:
        self.state, self.detail = state, detail
        self.waits_for = ""
        if state not in ACTIVE:
            self.distance = 0.0
            if state != State.PAUSED:
                self._ahead, self._patrol, self._follower = [], False, None
                self._item, self._to, self._every = "", "", False

    def _next_token(self) -> int:
        self._token += 1
        return self._token

    def _abandon(self) -> list[Effect]:
        """Invalidates the running goal, if any."""
        self._token += 1
        self._failures = 0
        self._target = None
        return [Cancel()] if self.state in ACTIVE else []

    def _order(self, task: Task, charge: bool = False) -> None:
        """A task given by a person, who has the last word: a low battery has to wait for it."""
        self._assign(task, charge)
        self._stopped, self._interrupted, self._losses = False, None, 0
        self._charge_due, self._finish_first = self._low and not charge, True

    def _assign(self, task: Task, charge: bool = False) -> None:
        """`charge`: the place is the station, and the robot is to charge there."""
        self._place, self._whole_building, self._charge = task.place, task.whole_building, charge
        self._ahead, self._patrol = list(task.ahead), task.patrol
        self._skipped = set(task.skipped)
        self._follower = None
        self._item, self._to, self._handling = task.item, task.to, None
        self._every, self._brought = task.every, task.brought
        self._here, self._put, self._tries, self._no_view = False, False, 0, False
        self._to_the_end = False
        if task.item and task.place:  # the arm may hold the box by now, or hold it no longer
            self._place = task.to if self.holding == task.item else PICKUP

    def _mode(self) -> str:
        return "on patrol, " if self._patrol else ""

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
        if self._item and self._handling is not None:
            return self._handle(self._handling)
        if self._sees_table():
            return self._handle(pick=True)
        if self._whole_building or self._charge:
            # A place saved under the station's name would end a search for it without a sign.
            return self._explore("")
        known = self._lookup(self._place)
        return self._navigate(known) if known else self._explore(self._place)

    def _navigate(self, place: Place) -> Navigate:
        self._token += 1
        self._target = place
        self.distance = 0.0
        self._set(State.NAVIGATING, f"{self._mode()}going to {place.name}")
        return Navigate(self._token, place)

    def _handle(self, pick: bool) -> Handle:
        self._token += 1
        self._handling = pick
        here = pick and self._here
        near = "" if here else PICKUP if pick else self._to
        self._set(State.HANDLING, f"{'picking up' if pick else 'putting down'} the {self._item}")
        return Handle(
            self._token,
            pick,
            "" if self._item == NEXT else self._item,
            self._lookup(near) if near else None,
            here,
            self._tries >= RETRIES,
        )

    def _explore(self, until_place: str) -> Explore:
        self._token += 1
        self.distance = 0.0
        goal = until_place or (self._place if self._charge else "")
        what = f"looking for {goal}" if goal else "exploring"
        self._set(State.EXPLORING, f"{self._mode()}{what}")
        return Explore(self._token, until_place)
