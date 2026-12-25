"""Deterministic parser from a transcript to a robot command.

The parser is strict on purpose: apart from STOP, a command is only recognised when its verb opens a
clause (after polite filler), so ordinary conversation around the robot does not move it. Anything
below the confidence threshold is UNKNOWN and the robot asks again.
"""

from __future__ import annotations

import re
from collections.abc import Sequence
from dataclasses import dataclass
from enum import IntEnum

from rapidfuzz import fuzz

DEFAULT_THRESHOLD = 0.6


class Action(IntEnum):
    """Mirrors the constants of ``rover_interfaces/msg/VoiceCommand``."""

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
    DELIVER = 20


# Actions that set the robot moving.
MOTION = frozenset(
    {Action.GO_TO, Action.EXPLORE, Action.RESUME, Action.RETURN_HOME, Action.DELIVER}
)


@dataclass(frozen=True)
class Intent:
    action: Action
    place: str = ""
    confidence: float = 0.0
    item: str = ""


UNKNOWN = Intent(Action.UNKNOWN)

_CONTRACTIONS = (
    (r"\bdon'?t\b", "do not"),
    (r"\bdoesn'?t\b", "does not"),
    (r"\bcan'?t\b", "can not"),
    (r"\bwon'?t\b", "will not"),
    (r"\bshouldn'?t\b", "should not"),
    (r"\bwhat'?s\b", "what is"),
    (r"\bwhere'?s\b", "where is"),
    (r"\blet'?s\b", "lets"),
    (r"\bi'?d\b", "i would"),
    (r"\bgonna\b", "going to"),
    (r"\bwanna\b", "want to"),
    (r"\bgotta\b", "got to"),
)

_CLAUSE_BREAK = re.compile(r"[,.;:!?]+|\b(?:but|instead|then)\b")

# Words and phrases that may precede the verb of a command without changing its meaning.
_FILLER = re.compile(
    r"^(?:(?:ok|okay|alright|all right|hey|hi|hello|yo|um+|uh+|er+|so|well|now|and|also|just|"
    r"please|kindly|actually|no|yes|yeah|right|robot|rover|buddy|quickly|quick|first|next|"
    r"could you|can you|would you|will you|could we|can we|you can|you may|you should|"
    r"you need to|i need you to|i want you to|i would like you to|i would like to|i want to|"
    r"i need to|we need to|lets|go ahead and|time to|be a dear and|for me|if you can|"
    r"if you could|if you would|i think you should|quickly now)\b\s*)+"
)
_TRAILING = re.compile(
    r"(?:\s*\b(?:please|now|for me|thanks|thank you|right now|right away|immediately|quickly|"
    r"robot|rover|again|instead|ok|okay|if you can|if you could|would you|will you|mate|"
    r"when you can|when you are ready|as fast as you can)\b)+$"
)

_STOP = re.compile(r"\b(?:stop|stops|halt|abort|cancel|freeze|emergency|whoa|woah)\b")
_NEGATED_STOP = re.compile(
    # "never mind stop" is a stop: only these words may stand between the negation and the verb.
    r"\b(?:not|never|without)\s+(?:(?:to|ever|you)\s+)?(?:stop|halt|abort|cancel|freeze)"
)
_NEGATION = re.compile(
    r"^(?:do not|never|you should not|you must not|no need to|not)\b|\b(?:do not|never)\s+"
    r"(?:go|move|drive|head|travel|walk|roll|take|bring|navigate)\b"
)
_STAY = re.compile(
    r"^(?:stay (?:there|here|put|where you are)|stay|do not move(?: a muscle)?|stand still|"
    r"hold it|enough|that is enough)$"
)

_PAUSE = re.compile(
    r"^(?:pause(?: (?:there|here|it|that|the (?:mission|task|robot)|for .+))?|"
    r"(?:wait|hold on|hang on|hold up)(?: (?:there|here|up|a (?:second|sec|moment|minute|bit)|"
    r"one (?:second|sec|moment|minute)|for .+))?|"
    r"(?:give me|just) (?:a|one) (?:second|sec|moment|minute)|one (?:second|sec|moment|minute))$"
)
_RESUME = re.compile(
    r"^(?:resume|continue|carry on|keep going|go on|proceed|keep moving|move on|get going|go)"
    r"(?: (?:on|with (?:it|that|your (?:task|mission|route))|the (?:mission|task|route)|"
    r"your (?:task|mission|route|way)|moving|going|driving|where you left off))?$"
)
_HOME = re.compile(
    r"^(?:(?:go|come|head|drive|return|get|move|navigate|roll)(?: (?:back|on back|on))?"
    r"(?: to)?(?: your| the)? (?:home|base|start|starting (?:point|position|spot|place))|"
    r"(?:go|come|head|drive) back to where (?:you|we) (?:started|began|were switched on)|"
    r"return to where (?:you|we) (?:started|began)|come (?:back|home)|return|"
    r"go back(?: to the beginning)?|back to (?:base|home|the start))$"
)
_EXPLORE = re.compile(
    r"^(?:(?:start |begin |go )?(?:explore|exploring|exploration)\b.*|"
    r"(?:start |begin |go )?(?:map|mapping|scan|scanning|survey|surveying|scout|scouting)"
    r"(?: out)?(?: (?:the|this|your))?(?: (?:whole|entire))?"
    r"(?: (?:area|building|warehouse|place|room|floor|surroundings|environment|space))?|"
    r"(?:take a |have a )?look around(?: the (?:building|warehouse|place))?|"
    r"go (?:and )?look around|learn (?:your way around|the (?:building|warehouse|layout))|"
    r"find your way around)$"
)
_STATUS = re.compile(
    r"^(?:(?:what is|give me|tell me|report|show me)?\s*(?:your |the |a )?"
    r"(?:current )?(?:status|progress)(?: report)?(?: update)?|"
    r"status|report(?: in)?|what are you (?:doing|up to)(?: right now)?|"
    r"where are you(?: (?:going|heading|now|at))?(?: now)?|"
    r"how far (?:is it|to go|away are you|do you have to go|is left)(?: left)?|"
    r"how much (?:further|farther|longer)(?: is it| do you have)?|"
    r"are you (?:there yet|nearly there|almost there|busy|done)|how is it going)$"
)
_LIST = re.compile(
    r"^(?:(?:list|name|show|tell me|read(?: me)?|say)(?: me)?(?: all)?(?: of)?"
    r"(?: the| your)?(?: known)? (?:places|locations|areas|spots)(?: you know(?: about)?)?|"
    r"(?:what|which) (?:places|locations|areas|spots) (?:do you know(?: about)?|have you "
    r"(?:found|seen|learned|got)|can you (?:go to|find|see)|are there)|"
    r"where can (?:you|we) go|what do you know)$"
)
_REMEMBER = re.compile(
    r"^(?:(?:remember|save|mark|store|record|note|bookmark)(?: (?:this|that|the|my|our|your))?"
    r"(?: current)?(?: (?:spot|place|location|position|point|area|one|here))? (?:as|at|to be)|"
    r"(?:call|name|label|tag)(?: (?:this|that))?"
    r"(?: (?:spot|place|location|position|point|area|one))?|"
    r"(?:remember|learn) that (?:this|here) is|this (?:spot|place|location) is(?: called)?|"
    # Speech recognition hears "this spot as" as "the spot is".
    r"remember (?:this|the) (?:spot|place|location) is)"
    r" (?P<name>.+)$"
)

_VERB = (
    r"(?:go|head|drive|move|navigate|travel|walk|roll|run|proceed|return|get|come|"
    r"make your way|find your way|swing by|pop over|nip over)"
)
_ESCORT = r"(?:take|bring|lead|guide|show|walk) (?:me|us)(?: the way)?"
_PREPOSITION = (
    r"(?:(?:back|over|on|down|up|across|along|straight|right|all the way)\s+)*"
    r"(?:to|too|two|toward|towards|into|onto|for|by|at)"
)
_GO_TO = re.compile(rf"^(?:{_VERB}|{_ESCORT})\s+{_PREPOSITION}\s+(?P<place>.+)$")
_GO_DIRECT = re.compile(r"^(?:visit|find|go find|go and find|reach)\s+(?P<place>.+)$")
_GO_NO_PREPOSITION = re.compile(rf"^(?:{_VERB}|{_ESCORT}|goto)\s+(?P<place>.+)$")

# Boxes the arm can fetch, and how speech recognition may write their colours.
_COLOURS = {"red": "red", "read": "red", "blue": "blue", "blew": "blue", "green": "green"}
_BOX = (
    rf"(?:the |a |that |this )?(?P<colour>{'|'.join(_COLOURS)}) (?:box|boxes|carton|parcel|package)"
)
_FETCH = re.compile(
    rf"^(?:bring|take|fetch|get|deliver|carry|move|pick up|grab|collect|put)(?: me| us)? {_BOX}"
    r"(?: up)?"
    r"(?: (?:and )?(?:(?:bring|take|carry|deliver|move|put) it )?"
    r"(?:over )?(?:to|two|too|at|in|into) (?P<place>.+))?$"
)
_PUT_DOWN = re.compile(
    r"^(?:(?:put|set|lay) (?:it|that|the (?:\w+ )?box) down|(?:put|set|lay) down (?:it|that|the "
    r"(?:\w+ )?box)|(?:drop|unload|release) (?:it|that|the (?:\w+ )?box))"
    r"(?: (?:here|there|on the floor))?$"
)

_AREA_WORD = r"(?:area|aria|arya|airia|zone|sector|section|point)"
_LETTERS = {
    "a": ("a", "ay", "aye", "eh", "hey", "ei"),
    "b": ("b", "bee", "be", "bea"),
    "c": ("c", "see", "sea", "cee", "si"),
    "d": ("d", "dee", "de"),
}
_LETTER_OF = {word: letter for letter, words in _LETTERS.items() for word in words}
_AREA = re.compile(rf"^{_AREA_WORD}\s*(?P<letter>[a-z]+)$")
# Spoken on their own these can only mean a lettered area.
_BARE_LETTERS = frozenset({"b", "c", "d", "bee", "dee"})

_ALIASES = {
    "charger": "charging station",
    "charging dock": "charging station",
    "charging point": "charging station",
    "charging corner": "charging station",
    "charge station": "charging station",
    "charging bay": "charging station",
    "loading dock": "loading bay",
    "loading area": "loading bay",
    "loading zone": "loading bay",
    "packing station": "packing area",
    "packing zone": "packing area",
}

# Things that follow "go to" in ordinary speech but are not places in a warehouse.
_NOT_PLACES = frozenset(
    "it there here this that them him her me us you one bed sleep hell heaven work war town "
    "school waste plan be do say know think see get make take have will can could should would "
    "something anything nothing somewhere anywhere nowhere pieces lunch dinner breakfast".split()
)
_NOT_PLACE_WORDS = frozenset(
    "is are was were be am do does did and or if when because what who how why that which with "
    "about of you i we they he she it my your me us them not to go yesterday tomorrow".split()
)
_FUZZY_MIN = 80.0
# What the signs in the building can say (rover_places' tag table).
SIGN_NAMES = ("charging station", "area A", "area B", "area C", "area D", "pick-up table")
_EITHER = re.compile(rf"^(?P<first>{_AREA_WORD}\s*[a-z]+) or (?P<second>{_AREA_WORD}\s*[a-z]+)$")
_TOPICALISED = re.compile(r"^(?P<place>.+?) is where (?:i|we) (?:want|need) you(?: to (?:be|go))?$")
# Polite or idiomatic ways of saying "go".
_REWRITES = (
    (r"\b(?:would|do) you mind (go|head|driv|mov)ing\b", r"\1"),
    (r"\bdriv\b", "drive"),
    (r"\bmov\b", "move"),
    (r"\b(?:get|take|send) yourself\b", "go"),
    (r"\boff you (?:go|pop)\b(?= to\b)", "go"),
)
# Speech recognition writes "dock 2" or "dock two" as it pleases.
_NUMBERS = {
    word: str(value)
    for value, word in enumerate(
        "one two three four five six seven eight nine ten eleven twelve".split(), start=1
    )
}


def normalise(text: str) -> str:
    """Lower-case, expand contractions and keep letters, digits and clause punctuation."""
    text = text.lower().replace("’", "'")
    for pattern, replacement in _CONTRACTIONS:
        text = re.sub(pattern, replacement, text)
    text = re.sub(r"'s\b", "s", text).replace("-", " ")
    text = re.sub(r"[^a-z0-9,.;:!? ]+", " ", text)
    text = re.sub(r"\s+", " ", text).strip()
    for pattern, replacement in _REWRITES:
        text = re.sub(pattern, replacement, text)
    return text


def _clauses(text: str) -> list[str]:
    # "do not go to A go to B": a second command verb after a negation starts a new clause.
    text = re.sub(
        r"(\b(?:not|never)\b.*?\b(?:to|towards)\b.+?)\s+((?:go|head|drive|move|take)\b)",
        r"\1, \2",
        text,
    )
    return [part.strip() for part in _CLAUSE_BREAK.split(text) if part and part.strip()]


def _strip_filler(clause: str) -> str:
    clause = _FILLER.sub("", clause).strip()
    previous = None
    while previous != clause:
        previous = clause
        clause = _TRAILING.sub("", clause).strip()
    return clause


def _clean_name(name: str) -> str:
    name = re.sub(r"\b(?:um+|uh+|er+)\b", " ", name)
    name = re.sub(r"^(?:(?:the|a|an|our|my|your)\s+)+", "", name.strip())
    return re.sub(r"\s+", " ", name).strip()


def _area_letter(name: str) -> str | None:
    match = _AREA.match(name)
    return _LETTER_OF.get(match["letter"]) if match else None


def _canonical(name: str) -> str:
    """Spelling-independent form of a place name, used on both sides of a comparison."""
    name = _clean_name(normalise(name).strip(" ,.;:!?"))
    letter = _area_letter(name)
    if letter:
        return f"area {letter}"
    name = " ".join(_NUMBERS.get(word, word) for word in name.split())
    return _ALIASES.get(name, name)


def match_place(spoken: str, known_places: Sequence[str]) -> tuple[str, float]:
    """Resolve a spoken destination to ``(name, confidence)``; ``("", 0.0)`` if implausible."""
    name = _clean_name(spoken)
    if name in _BARE_LETTERS:
        name = f"area {_LETTER_OF[name]}"
    name = _canonical(name)
    if not name:
        return "", 0.0

    known = {_canonical(place): place for place in known_places}
    if name in known:
        return known[name], 0.95

    letter = _area_letter(name)
    if letter:
        # Never fuzzy-match between lettered areas: "area a" and "area b" differ by one character.
        for key, place in known.items():
            if key == letter:
                return place, 0.95
        return f"area {letter.upper()}", 0.85

    best_score, best = 0.0, ""
    for key, place in known.items():
        if _area_letter(key) or len(key) == 1:
            continue
        score = fuzz.ratio(name, key)
        if score > best_score:
            best_score, best = score, place
    if best_score >= _FUZZY_MIN:
        return best, 0.9 * best_score / 100.0

    if name in _ALIASES.values():
        return name, 0.85
    words = name.split()
    plausible = (
        len(words) <= 4
        and len(name) >= 3
        and words[0] not in _NOT_PLACES
        and not _NOT_PLACE_WORDS.intersection(words)
        and not re.fullmatch(_AREA_WORD, name)
    )
    return (name, 0.65) if plausible else ("", 0.0)


def _go_to(clause: str, known_places: Sequence[str]) -> Intent | None:
    if topic := _TOPICALISED.match(clause):
        clause = f"go to {topic['place']}"
    for pattern, needs_known in ((_GO_TO, False), (_GO_DIRECT, True), (_GO_NO_PREPOSITION, True)):
        match = pattern.match(clause)
        if not match:
            continue
        if either := _EITHER.match(_clean_name(match["place"])):
            names = [match_place(either[key], known_places)[0] for key in ("first", "second")]
            if all(names):
                # Two candidates: ask, do not pick.
                return Intent(Action.UNKNOWN, " or ".join(names), DEFAULT_THRESHOLD)
        place, confidence = match_place(match["place"], known_places)
        # Without "to", only a place the robot can be sure about counts.
        if place and (not needs_known or confidence >= 0.8):
            return Intent(Action.GO_TO, place, confidence)
    return None


def _deliver(clause: str, known_places: Sequence[str]) -> Intent | None:
    if _PUT_DOWN.match(clause):
        return Intent(Action.DELIVER, confidence=0.9)
    match = _FETCH.match(clause)
    if not match:
        return None
    item = f"{_COLOURS[match['colour']]} box"
    if match["place"] is None:
        return Intent(Action.DELIVER, "", 0.9, item)
    if either := _EITHER.match(_clean_name(match["place"])):
        names = [match_place(either[key], known_places)[0] for key in ("first", "second")]
        if all(names):
            return Intent(Action.UNKNOWN, " or ".join(names), DEFAULT_THRESHOLD)
    place, confidence = match_place(match["place"], known_places)
    return Intent(Action.DELIVER, place, confidence, item) if place else None


def _parse_clause(clause: str, known_places: Sequence[str], alone: bool) -> Intent | None:
    remember = _REMEMBER.match(clause)
    if remember:
        name = _canonical(remember["name"])
        either = _EITHER.match(name)  # an unresolved choice is not a name
        if name and len(name.split()) <= 5 and name not in _NOT_PLACES and not either:
            known = {_canonical(place): place for place in known_places}
            return Intent(Action.REMEMBER, known.get(name, name), 0.9)
        return None
    for pattern, action in (
        (_PAUSE, Action.PAUSE),
        (_RESUME, Action.RESUME),
        (_HOME, Action.RETURN_HOME),
        (_EXPLORE, Action.EXPLORE),
        (_STATUS, Action.STATUS),
        (_LIST, Action.LIST_PLACES),
    ):
        if pattern.match(clause):
            return Intent(action, confidence=0.95)
    if deliver := _deliver(clause, known_places):
        return deliver
    go = _go_to(clause, known_places)
    if go:
        return go
    # A place said on its own is taken as a destination only if it is unmistakable, and not
    # when it is one item of a list.
    if not alone:
        return None
    bare = _canonical(clause)
    known = {_canonical(place): place for place in known_places}
    if bare in known:
        return Intent(Action.GO_TO, known[bare], 0.7)
    if _area_letter(bare):
        return Intent(Action.GO_TO, f"area {bare[-1].upper()}", 0.7)
    return None


def parse(
    transcript: str,
    known_places: Sequence[str] = (),
    threshold: float = DEFAULT_THRESHOLD,
    vocabulary: Sequence[str] | None = None,
) -> Intent:
    """Parse one utterance. STOP wins over everything else in it.

    With a ``vocabulary`` (the names signs can carry), the robot never sets off for a name that is
    neither in it nor in ``known_places``: the result is UNKNOWN with that name as ``place``.
    """
    if vocabulary is not None:
        known_places = tuple(known_places)
        have = {_canonical(place) for place in known_places}
        known_places += tuple(v for v in vocabulary if _canonical(v) not in have)
    closed = vocabulary is not None
    clauses = _clauses(normalise(transcript))
    if any(_STOP.search(c) and not _NEGATED_STOP.search(c) for c in clauses):
        return Intent(Action.STOP, confidence=1.0)

    alone = sum(bool(_strip_filler(clause)) for clause in clauses) == 1
    negated = False
    pause: Intent | None = None
    for raw in clauses:
        clause = _strip_filler(raw)
        if _STAY.match(clause) or _STAY.match(raw):
            return Intent(Action.STOP, confidence=0.9)
        if _NEGATION.search(clause):
            # "do not go" cancels; "do not stop" or "do not forget" mean nothing to us.
            negated = negated or bool(
                re.search(
                    r"\b(?:go|move|drive|head|travel|walk|roll|take|bring|navigate)\b", clause
                )
            )
            continue
        intent = _parse_clause(clause, known_places, alone)
        if intent is None or intent.confidence < threshold:
            continue
        if closed and intent.action in (Action.GO_TO, Action.DELIVER) and intent.place:
            if _canonical(intent.place) not in {_canonical(p) for p in known_places}:
                return Intent(Action.UNKNOWN, intent.place, intent.confidence)
        if intent.action is Action.PAUSE:
            pause = pause or intent
            continue
        return intent
    if pause:
        return pause
    if negated:
        # Told what not to do and given no alternative: cancelling is the safe reading.
        return Intent(Action.STOP, confidence=0.8)
    return UNKNOWN
