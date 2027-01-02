"""Which robot an order is for, and which free robot is nearest. Without ROS."""

from __future__ import annotations

import math
import re
from collections.abc import Mapping
from enum import Enum

NUMBERS = ("one", "two", "three", "four")
CALLED = tuple(f"robot_{n}" for n in range(1, len(NUMBERS) + 1))
ROBOTS = CALLED[:2]  # the fleet, unless the launch file says otherwise

_ORDER_VERB = (
    r"(?:go|drive|head|come|return|stop|halt|pause|wait|resume|continue|carry|explore|patrol|"
    r"follow|charge)"
)
_NUMBER = rf"(?P<number>one|won|1|two|too|2|three|3|four|4|to(?=[\s,]+{_ORDER_VERB}\b))"
_ROBOT = rf"(?:robot|rover)(?:\s+number)?\s+{_NUMBER}\b"
_FILLER = r"^(?:(?:hey|okay|ok|please)[\s,]+)*"
_NAMED = re.compile(rf"{_FILLER}{_ROBOT}[\s,.:!]*(?P<rest>.*)$", re.IGNORECASE)
_SEND = re.compile(
    rf"{_FILLER}send\s+(?:(?:a|any|one|another|the nearest)\s+(?:robot|rover)|{_ROBOT})\s+"
    r"(?P<rest>(?:back\s+)?(?:to|home)\b.*)$",
    re.IGNORECASE,
)
_ALL = re.compile(
    rf"{_FILLER}(?:all|both)(?:\s+(?:of you|(?:the\s+)?(?:robots|rovers)))?[\s,.:!]+(?P<rest>.+)$",
    re.IGNORECASE,
)
_NUMBER_OF = {
    **{word: n for n, word in enumerate(NUMBERS)},
    **{str(n): n - 1 for n in range(1, len(NUMBERS) + 1)},
    **{"won": 0, "too": 1, "to": 1},  # as the recogniser hears them
}


class To(Enum):
    ANYBODY = "anybody"
    EVERYBODY = "everybody"


def spoken_name(robot: str) -> str:
    """How people call it: robot_2 is "robot two"."""
    return f"robot {NUMBERS[CALLED.index(robot)]}"


def address(text: str) -> tuple[str | To, str]:
    """(robot or To, the order without the address).

    "Robot two, go to area B" is for robot_2, "send a robot to area C" and "go to area C" are for
    anybody.
    """
    text = text.strip()
    for pattern in (_SEND, _NAMED):
        if match := pattern.match(text):
            number = match["number"]
            rest = f"go {match['rest']}" if pattern is _SEND else match["rest"]
            return (CALLED[_NUMBER_OF[number.lower()]] if number else To.ANYBODY), rest
    if match := _ALL.match(text):
        return To.EVERYBODY, match["rest"]
    return To.ANYBODY, text


def nearest(distances: Mapping[str, float]) -> str | None:
    """The robot with the shortest way; the lower number at the same distance."""
    reachable = {name: d for name, d in distances.items() if math.isfinite(d)}
    return min(sorted(reachable), key=reachable.get, default=None)


def path_length(points) -> float:
    return sum(math.dist(a, b) for a, b in zip(points, points[1:], strict=False))
