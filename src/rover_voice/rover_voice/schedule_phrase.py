"""The time in an order such as "patrol every evening at eight". No ROS in here."""

from __future__ import annotations

import re
from dataclasses import dataclass

_WORDS = "one two three four five six seven eight nine ten eleven twelve".split()
_NUMBERS = {word: n for n, word in enumerate(_WORDS, 1)} | {
    "a": 1,
    "an": 1,
    "fifteen": 15,
    "twenty": 20,
    "thirty": 30,
    "forty five": 45,
}
_HOUR = rf"(?:\d{{1,2}}|{'|'.join(_WORDS)})"
_PART = r"(?:morning|afternoon|evening|night)"
_TIME = (
    rf"(?P<hour>{_HOUR})(?:(?P<sep>:| )(?P<minute>\d\d|fifteen|thirty|forty five))?"
    rf"(?: o ?clock)?(?: (?P<half>am|pm|a m|p m))?(?: (?:in the |at )?(?P<part>{_PART}))?"
)
_DAILY = rf"(?:every (?P<every>day|{_PART})|(?P<daily>daily))(?: at {_TIME})"
_ONCE = rf"(?:(?P<tonight>tonight|this evening) )?at {_TIME}"
_AFTER = (
    rf"in (?P<count>\d{{1,3}}|{'|'.join(_NUMBERS)}) (?P<unit>second|minute|hour)s?(?: from now)?"
)
_PATTERNS = [
    re.compile(pattern)
    for when in (_DAILY, _ONCE, _AFTER)
    for pattern in (rf"^(?P<order>.+?),? {when}$", rf"^{when},? (?P<order>.+)$")
]
_LIST = re.compile(
    r"^(?:what is (?:scheduled|on (?:the|your) schedule)|(?:show|tell|read)(?: me)? "
    r"(?:the|your) schedule)$"
)
_CLEAR = re.compile(
    r"^(?:forget|clear|delete|remove|empty) (?:(?:the|my|your|all) )*"
    r"(?:schedule|scheduled (?:jobs|orders))$"
)


@dataclass(frozen=True)
class Phrase:
    """`when`: "daily 20:00", "at 20:00", "in 120" (seconds), "list", "clear", or "" when
    morning or evening was not said. `order` is what to do then."""

    when: str
    order: str = ""


def match(text: str) -> Phrase | None:
    """`text` is normalised: lower case, no punctuation but ,.;:!?"""
    text = text.strip(" .!?,")
    text = re.sub(r"^(?:please )|(?: please)$", "", text)
    if _LIST.match(text):
        return Phrase("list")
    if _CLEAR.match(text):
        return Phrase("clear")
    for pattern in _PATTERNS:
        if found := pattern.match(text):
            parts = found.groupdict()
            return Phrase(_when(parts), parts["order"].strip(" ,"))
    return None


def _number(word: str) -> int:
    return int(word) if word.isdigit() else _NUMBERS[word]


def _when(parts: dict) -> str:
    if parts.get("count"):
        seconds = {"second": 1, "minute": 60, "hour": 3600}[parts["unit"]]
        return f"in {_number(parts['count']) * seconds}"
    hour = _number(parts["hour"])
    minute = _number(parts["minute"]) if parts["minute"] else 0
    every = parts.get("every")
    part = parts["part"] or (every if every != "day" else None)
    part = part or ("evening" if parts.get("tonight") else None)
    half = parts["half"].replace(" ", "") if parts["half"] else None
    if hour > 23 or minute > 59:
        return ""
    if half:
        hour = hour % 12 + (12 if half == "pm" else 0)
    elif part == "morning":
        hour %= 12
    elif part in ("afternoon", "evening") and hour <= 12:
        hour = hour % 12 + 12
    elif part == "night" and hour <= 12:  # nine at night is 21:00, two at night is 02:00
        hour = hour % 12 + (12 if 5 <= hour < 12 else 0)
    elif 1 <= hour <= 12 and parts["sep"] != ":":
        return ""  # eight o'clock: morning or evening?
    return f"{'daily' if every or parts.get('daily') else 'at'} {hour:02d}:{minute:02d}"
