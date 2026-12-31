"""Deterministic parser from a transcript to a robot command.

The parser is strict on purpose: apart from STOP, a command is only recognised when its verb opens a
clause (after polite filler), so ordinary conversation around the robot does not move it. Anything
below the confidence threshold is UNKNOWN and the robot asks again.
"""

from __future__ import annotations

import re
from collections.abc import Sequence
from dataclasses import dataclass, replace
from enum import IntEnum

from rapidfuzz import fuzz

from rover_voice import schedule_phrase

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
    PATROL = 10
    CHARGE = 11
    FOLLOW = 12
    WHERE = 13
    SCHEDULE = 14
    SWEEP = 16
    DELIVER = 20


# Actions that set the robot moving.
MOTION = frozenset(
    {
        Action.GO_TO,
        Action.EXPLORE,
        Action.RESUME,
        Action.RETURN_HOME,
        Action.PATROL,
        Action.CHARGE,
        Action.FOLLOW,
        Action.DELIVER,
        Action.SWEEP,
    }
)


@dataclass(frozen=True)
class Intent:
    action: Action
    place: str = ""
    confidence: float = 0.0
    stops: tuple[str, ...] = ()
    """Every place in order, `place` first, when several were named."""
    item: str = ""


BEST_ORDER = "best"  # Intent.item of a trip whose order the robot may choose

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
    r"(?:go|move|drive|head|travel|walk|roll|take|bring|navigate|patrol|follow)\b"
)
_STAY = re.compile(
    r"^(?:stay (?:there|here|put|where you are)|stay|do not move(?: a muscle)?|stand still|"
    r"hold it|enough|that is enough|no more patrol(?:s|ling)?|"
    r"(?:end|finish|quit) (?:(?:the|this|your) )?patrol(?:ling)?)$"
)
# In a negated clause: what the robot is told not to do. "do not stop patrolling" is no such thing.
_FORBIDS_MOTION = re.compile(
    r"\b(?:go|move|drive|head|travel|walk|roll|take|bring|navigate|follow)\b|"
    r"^(?!.*\b(?:stop|halt|abort|cancel|freeze)\b).*\bpatrol(?:ling)?\b"
)
# Without a comma this "no" belongs to the patrol: "no patrol tonight".
_NO_PATROL = re.compile(r"\bno patrol(?:s|ling)?\b")

_PAUSE = re.compile(
    r"^(?:pause(?: (?:there|here|it|that|the (?:mission|task|robot|patrol)|for .+))?|"
    r"(?:wait|hold on|hang on|hold up)(?: (?:there|here|up|a (?:second|sec|moment|minute|bit)|"
    r"one (?:second|sec|moment|minute)|for .+))?|"
    r"(?:give me|just) (?:a|one) (?:second|sec|moment|minute)|one (?:second|sec|moment|minute))$"
)
_RESUME = re.compile(
    r"^(?:resume|continue|carry on|keep going|go on|proceed|keep moving|keep patrolling|"
    r"move on|get going|go)"
    r"(?: (?:on|with (?:it|that|(?:the|your) (?:task|mission|route|patrol|tour|round))|"
    r"the (?:mission|task|route|patrol)|"
    r"your (?:task|mission|route|way|patrol)|moving|going|driving|patrolling|where you left off))?$"
)
_HOME = re.compile(
    r"^(?:(?:go|come|head|drive|return|get|move|navigate|roll)(?: (?:back|on back|on))?"
    r"(?: to)?(?: your| the)? (?:home|base|start|starting (?:point|position|spot|place))|"
    r"(?:go|come|head|drive) back to where (?:you|we) (?:started|began|were switched on)|"
    r"return to where (?:you|we) (?:started|began)|come (?:back|home)|return|"
    r"go back(?: to the beginning)?|back to (?:base|home|the start))$"
)
# Naming the station ("go to the charger") only drives there; these ask for power.
_POWER = r"(?: (?:yourself|(?:your|the) batter(?:y|ies)))?"
# A single "dock", "charged" or "charging" is more likely a scrap of a sentence than an order.
_CHARGING = (
    rf"(?:(?:(?:go|start|begin|get)(?: back)? (?:and |to )?"
    rf"(?:charge|recharge|charging|recharging|charged|recharged)|"
    rf"(?:and |to )?(?:charge|recharge))(?: up)?{_POWER}(?: up)?|"
    r"(?:go )?(?:and )?(?:get|have) (?:a|some) (?:re)?charge|"
    r"(?:go (?:and )?(?:dock|plug)(?: yourself)?|(?:and )?(?:dock|plug) yourself)(?: in)?|"
    r"(?:go )?(?:and )?top up(?: (?:yourself|your battery))?)"
)
_CHARGE = re.compile(rf"^{_CHARGING}$")
# The robot also goes to charge by itself, so there has to be a way to call that off.
_NO_CHARGE = re.compile(
    r"^(?:(?:you|i) )?(?:do not|never|not|(?:should|must|need) not|(?:do not|no) need to|"
    rf"do not (?:want|need) you to)(?: to)? (?:{_CHARGING}|dock)$"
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
    r"are you (?:there yet|nearly there|almost there|busy|done|charging)|how is it going|"
    r"how much (?:battery|charge|power)(?: do you have| have you got| is)?(?: left)?|"
    r"(?:(?:what is|how is|check) )?(?:your |the )?battery(?: (?:level|status|charge))?)$"
)
# A question about a thing, answered by the inventory. Questions about the robot are STATUS.
_WHERE = re.compile(
    r"^(?:where (?:is|are)|where can (?:i|we) find|where did (?:i|we) (?:put|leave)|"
    r"do you know where) (?:(?:the|a|an|my|our|some|those) )?"
    r"(?P<thing>(?!(?:you|it|we|i|he|she|they|that|this)\b)[a-z ]+?)(?: (?:is|are))?$"
)
_SWEEP = re.compile(
    r"^(?:(?:start |begin |go )?(?:sweep|sweeping|clean|cleaning|vacuum)(?: up)?) (?P<place>.+)$"
)
_LIST = re.compile(
    r"^(?:(?:list|name|show|tell me|read(?: me)?|say)(?: me)?(?: all)?(?: of)?"
    r"(?: the| your)?(?: known)? (?:places|locations|areas|spots)(?: you know(?: about)?)?|"
    r"(?:what|which) (?:places|locations|areas|spots) (?:do you know(?: about)?|have you "
    r"(?:found|seen|learned|got)|can you (?:go to|find|see)|are there)|"
    r"where can (?:you|we) go|what do you know)$"
)
_PERSON = r"(?:person|human|man|woman|guy|lady|worker|colleague|one)"
_WHOM = (
    rf"(?:me|us|him|her|them|(?:that|this|the)(?: \w+)? {_PERSON}|"
    rf"{_PERSON}|somebody|someone|whoever is)"
)
# "Me" is whoever is in front of the robot; which of them is up to the mission.
_FOLLOW = re.compile(
    rf"^(?:(?:start |begin |keep |go )?follow(?:ing)?|(?:come|tag|walk) along with|come with|"
    rf"walk behind|stay (?:with|behind|close to)|keep up with) {_WHOM}"
    r"(?: (?:there|over there|here|around|closely|ahead|in front(?: of you)?|"
    r"(?:ahead|in front) of you|everywhere|wherever i go|to .+))?$"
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
_FETCH_ALL = re.compile(
    r"^(?:bring|take|fetch|get|deliver|carry|move|put)(?: me| us)? "
    r"(?:(?:all|all of)(?: the| these| those)? (?:boxes|cartons|parcels|packages)|"
    r"every (?:single )?(?:box|carton|parcel|package)|everything)"
    r"(?: (?:from|on|off) the table)?(?: over)? (?:to|two|too|at|in|into|on) (?P<place>.+)$"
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
    "e": ("e", "ee"),
    "f": ("f", "ef", "eff", "af", "app"),
    "g": ("g", "gee", "jee"),
    "h": ("h", "aitch", "haitch", "age"),
}
_LETTER_OF = {word: letter for letter, words in _LETTERS.items() for word in words}
_AREA = re.compile(rf"^{_AREA_WORD}\s*(?P<letter>[a-z]+)$")
# "Area A" at the end of a sentence is also heard as "area, eh?". An area without its letter is no
# name yet, so the comma cannot be the end of one.
_TORN_LETTER = re.compile(
    rf"\b({_AREA_WORD}),\s*({'|'.join(sorted(_LETTER_OF, key=len, reverse=True))})(?=[.!?]*$)"
)
# Spoken on their own these can only mean a lettered area.
_BARE_LETTERS = frozenset({*"bcdefgh", "bee", "dee", "eff", "gee", "aitch", "haitch"})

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

# Last words of names that speech recognition writes as another word: "the south. 8." was the south
# gate, "the East Inn" the east end. They count only where that makes the name of a known place.
_HEARD_AS = {"8": "gate", "eight": "gate", "inn": "end"}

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
# What the signs of any building can say, in the order of rover_places' tag table.
SIGN_NAMES = (
    "charging station",
    *(f"area {letter}" for letter in "ABCD"),
    "pick-up table",
    *(f"area {letter}" for letter in "EFGH"),
)
_EITHER = re.compile(rf"^(?P<first>{_AREA_WORD}\s*[a-z]+) or (?P<second>{_AREA_WORD}\s*[a-z]+)$")
_TOPICALISED = re.compile(r"^(?P<place>.+?) is where (?:i|we) (?:want|need) you(?: to (?:be|go))?$")

# -- several places in one sentence
HOME = "home"  # as the place registry calls where the robot was switched on
_LINK = r"(?:and|then|after that|afterwards|followed by)"
# What stands between two places: punctuation, linking words or both.
_JOINT = re.compile(rf"[\s,.;:!?]*(?:[,.;:!?]|\b{_LINK}\b)(?:[\s,.;:!?]|\b{_LINK}\b)*")
_LINKS = re.compile(rf"\s*\b{_LINK}\b\s*")
_LINKED = re.compile(rf"\b{_LINK}\b")
_SENTENCE_END = re.compile(r"[.;:!?]")
# The speaker takes something back or offers a choice: this is no longer a plain list.
_CORRECTION = re.compile(
    r"\b(?:no|nope|not|never|without|except|excluding|skip|leave out|sorry|actually|rather|wait|"
    r"but|instead|i mean|make (?:that|it)|forget (?:it|that)|scratch that|or)\b"
)
_OR_BUT = re.compile(r"\b(?:or|but)\b")
_PATROL = re.compile(
    r"^(?:(?:go|start|begin|do)\s+(?:on\s+)?(?:(?:a|the|your)\s+)?)?"
    r"patrol(?:ling)?\b\s*(?P<place>.*)$"
)
_ALL_AREAS = re.compile(
    r"^(?:around )?(?:(?:all|every|each)(?: of)?(?: the| your)?(?: known)? areas?|"
    r"(?:the )?(?:known )?areas|the (?:whole |entire )?(?:warehouse|building)|everywhere)$"
)
_PLURAL_AREAS = re.compile(r"\b(area|zone|sector|section)s\b(?=\s+[a-z]+$)")
_TO = re.compile(r"^(?:(?:back|over|on)\s+)*(?:to|of|between|both)\s+(?:both\s+)?")
_ORDER = re.compile(r"\s+(?:first|next|last|afterwards)$")
_HOME_NOUN = re.compile(r"^(?:back )?(?:home|(?:the )?(?:base|start|starting (?:point|position)))$")
_STARTS_WITH_VERB = re.compile(rf"^(?:{_VERB}|{_ESCORT}|visit|find|reach|back to)\b")
# Letters that may follow "area A and" on their own. No homophones: "area A and see" is not C.
_LIST_LETTERS = {"b": "b", "bee": "b", "c": "c", "cee": "c", "d": "d", "dee": "d"}

# Polite or idiomatic ways of saying "go".
_REWRITES = (
    (r"\b(?:would|do) you mind (go|head|driv|mov)ing\b", r"\1"),
    (r"\bdriv\b", "drive"),
    (r"\bmov\b", "move"),
    (r"\b(?:get|take|send) yourself\b", "go"),
    (r"\boff you (?:go|pop)\b(?= to\b)", "go"),
    # Also what is left when somebody speaks to several robots.
    (
        r"\b(?:send|sent) (?:(?:a|any|another|one|our|the|your) )?(?:robot|rover)s?\b"
        r"(?= (?:(?:back )?(?:to|too|two)|(?:back )?home)\b)",
        "go",
    ),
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
    text = _TORN_LETTER.sub(r"\1 \2", text)
    for pattern, replacement in _REWRITES:
        text = re.sub(pattern, replacement, text)
    return text


def _clauses(text: str) -> list[tuple[str, str]]:
    """The clauses of a sentence, each with the text from its start to the end."""
    # "do not go to A go to B": a second command verb after a negation starts a new clause.
    text = re.sub(
        r"(\b(?:not|never)\b.*?\b(?:to|towards)\b.+?)\s+((?:go|head|drive|move|take)\b)",
        r"\1, \2",
        text,
    )
    breaks = [match.span() for match in _CLAUSE_BREAK.finditer(text)]
    starts = [0, *(end for _, end in breaks)]
    ends = [*(start for start, _ in breaks), len(text)]
    parts = [(text[a:b].strip(), text[a:].strip()) for a, b in zip(starts, ends, strict=True)]
    return [part for part in parts if part[0]]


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


def _mended(text: str, known_places: Sequence[str]) -> str:
    """Puts back the last word of a known name that a full stop or comma has torn off."""
    for place in known_places:
        head, _, last = _canonical(place).rpartition(" ")
        heard = [word for word, meant in _HEARD_AS.items() if meant == last]
        if head and heard:
            ending = "|".join([last, *heard])
            text = re.sub(rf"\b({re.escape(head)})[.,]\s*({ending})(?=[.!?]*$)", r"\1 \2", text)
    return text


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

    head, _, last = name.rpartition(" ")
    if (meant := f"{head} {_HEARD_AS.get(last)}") in known:
        return known[meant], 0.85
    begun = [place for key, place in known.items() if key.startswith(f"{name} ")]
    if len(begun) == 1 and not re.fullmatch(_AREA_WORD, name):
        return begun[0], 0.7  # "the pick-up", and no other name begins like that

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
    every = _FETCH_ALL.match(clause)
    match = every or _FETCH.match(clause)
    if not match:
        return None
    item = "all" if every else f"{_COLOURS[match['colour']]} box"
    if match["place"] is None:
        return Intent(Action.DELIVER, "", 0.9, item=item)
    if either := _EITHER.match(_clean_name(match["place"])):
        names = [match_place(either[key], known_places)[0] for key in ("first", "second")]
        if all(names):
            return Intent(Action.UNKNOWN, " or ".join(names), DEFAULT_THRESHOLD)
    place, confidence = match_place(match["place"], known_places)
    return Intent(Action.DELIVER, place, confidence, item=item) if place else None


class _NotAPlace(Exception):
    """Something in a list that is not even an attempt at a place."""


class _Stops:
    """The places of one sentence, in order."""

    def __init__(self, known_places: Sequence[str], closed: bool) -> None:
        self._known_places = known_places
        self._known = {_canonical(place): place for place in known_places}
        self._closed = closed
        self._lettered = self._plural = False
        self.names: list[str] = []
        self.unknown = ""
        """The first name nobody knows, or a choice such as "area B or area D"."""
        self.confidence = 0.95

    def joined(self, text: str) -> str:
        """Makes one word of a saved name such as "pick and pack"."""
        for name in self._known:
            if " and " in name:
                text = re.sub(rf"\b{re.escape(name)}\b", name.replace(" ", "_"), text)
        return text

    def hedged(self, item: str) -> bool:
        """A place with an "or" or "but": "B or C", "or area B", "area B but not area C"."""
        pieces = [_strip_filler(piece) for piece in _OR_BUT.split(item)]
        return len(pieces) > 1 and any(
            _area_letter(_canonical(piece))
            or _canonical(piece) in self._known
            or (self._lettered and piece in _LIST_LETTERS)
            for piece in pieces
        )

    def add(self, item: str) -> None:
        item = _ORDER.sub("", _TO.sub("", item)).replace("_", " ")
        self._plural = self._plural or bool(_PLURAL_AREAS.search(item))
        item = _PLURAL_AREAS.sub(r"\1", item)
        if self._lettered and (item in _LIST_LETTERS or (self._plural and item == "a")):
            item = f"area {_LIST_LETTERS.get(item, item)}"
        if either := _EITHER.match(_clean_name(item)):
            choice = [match_place(either[key], self._known_places)[0] for key in either.groupdict()]
            if all(choice):
                self.unknown = self.unknown or " or ".join(choice)
                return
        if _CORRECTION.search(item):
            raise _NotAPlace
        if _HOME.match(item) or (_HOME_NOUN.match(item) and _canonical(item) not in self._known):
            name, confidence = self._known.get(HOME, HOME), 0.95
        else:
            name, confidence = match_place(item, self._known_places)
        if not name:
            raise _NotAPlace
        key = _canonical(name)
        self._lettered = self._lettered or bool(_area_letter(key))
        if key not in self._known and key != HOME and (self._closed or confidence < 0.8):
            self.unknown = self.unknown or name
            return
        self.confidence = min(self.confidence, confidence)
        if self.names[-1:] != [name]:
            self.names.append(name)


def _destination(clause: str) -> str | None:
    """What a clause such as "go to X" names, without judging it."""
    if _HOME.match(clause):
        return clause
    matches = (pattern.match(clause) for pattern in (_GO_TO, _GO_DIRECT, _GO_NO_PREPOSITION))
    return next((match["place"] for match in matches if match), None)


def _several(text: str, known_places: Sequence[str], closed: bool) -> Intent | None:
    """A tour ("go to area A, then area C") or a patrol, if `text` begins with one.

    None leaves the sentence to the rules for a single place. Anything wrong with a list (a name
    nobody knows, a choice, a correction, a cut-off end) makes the robot ask: it never drives just
    the part it did understand.
    """
    stops = _Stops(known_places, closed)
    text = stops.joined(text)
    joints = list(_JOINT.finditer(text))
    ends = [*(joint.start() for joint in joints), len(text)]

    first = _strip_filler(text[: ends[0]])
    patrol = _PATROL.match(first)
    everywhere = bool(patrol and _ALL_AREAS.match(patrol["place"]))
    named = patrol["place"] if patrol else _destination(first)
    if named is None:
        return None
    try:
        if named and not everywhere:
            stops.add(named)
    except _NotAPlace:
        return UNKNOWN if patrol else None
    if stops.unknown and not patrol and not _GO_TO.match(first):
        return None  # without "to", only a place the robot can be sure about counts

    listed = False  # a linking word was followed by a place, known or not, or an unknown one named
    broken = False  # ... or by something else
    rest = ""
    for joint, end in zip(joints, ends[1:], strict=True):
        linked = bool(_LINKED.search(joint[0]))
        said = text[joint.end() : end]
        item = _strip_filler(said)
        if not linked and not item and not _CORRECTION.search(said):
            continue  # "area A, please, area B"
        verb = bool(_STARTS_WITH_VERB.match(item) or _HOME.match(item))
        if not linked and (verb or _SENTENCE_END.search(joint[0])):
            rest = text[joint.end() :]  # a sentence of its own
            break
        try:
            swapped = not linked and re.search(r"\binstead\b", said)  # "area A, area B instead"
            if _CORRECTION.match(said) or swapped or (verb and patrol):
                raise _NotAPlace
            if _parse_clause(item, known_places, alone=False) and not verb:
                raise _NotAPlace  # another command
            stops.add((_destination(item) or "") if verb else item)
        except _NotAPlace:
            hedged = stops.hedged(item)
            broken = linked or hedged
            listed = listed or hedged
            rest = text[joint.end() :]
            break
        # "area A, area E" and "area A, the kitchen" are lists; "area A, good robot" is not.
        if stops.unknown and (
            item.startswith("the ") or re.match(rf"{_AREA_WORD}\b", stops.unknown)
        ):
            listed = True
        listed = listed or linked

    if not patrol and not listed and len(stops.names) < 2:
        return None
    if stops.unknown:
        return Intent(Action.UNKNOWN, stops.unknown, DEFAULT_THRESHOLD)
    after = [_strip_filler(clause) for clause, _ in _clauses(rest)]
    if (
        broken
        or (everywhere and stops.names)
        or _CORRECTION.search(rest)
        or any(_STAY.match(c) or _parse_clause(c, known_places, alone=True) for c in after)
    ):
        return UNKNOWN
    place = stops.names[0] if stops.names else ""
    several = tuple(stops.names) if len(stops.names) > 1 else ()
    action = Action.PATROL if patrol else Action.GO_TO
    return Intent(action, place, stops.confidence, several)


def _with_charging(
    clauses: Sequence[tuple[str, str]], known_places: Sequence[str]
) -> Intent | None:
    """An order to charge and another one in the same sentence, in any order.

    "go to the charger and charge" is one order. Everything else is more than a trip can hold, so
    the robot says that and does not do just one half: UNKNOWN, with "charge" among the `stops`.
    """
    stops: list[str] = []
    station = moves = False
    for raw, _ in clauses:
        clause = _strip_filler(raw)
        if _NEGATION.search(clause) or _NO_CHARGE.match(clause) or _NO_CHARGE.match(raw):
            continue
        # "go and charge" is one piece, "charge and go home" is two.
        whole = _LINKS.sub(" and ", clause).removesuffix(" and ")
        for piece in [whole] if _CHARGE.match(whole) else _LINKS.split(clause):
            piece = _strip_filler(piece)
            if _CHARGE.match(piece):
                stops.append("charge")
            elif _PATROL.match(piece):
                stops.append("patrol")
            elif piece != "go" and (intent := _parse_clause(piece, known_places, alone=True)):
                if _canonical(intent.place) == "charging station":
                    station = True
                elif intent.action in MOTION:
                    moves = True
                    home = intent.action is Action.RETURN_HOME
                    stops.append(HOME if home else intent.place or intent.action.name.lower())
    if "charge" not in stops:
        return None
    if moves or "patrol" in stops:
        return Intent(Action.UNKNOWN, confidence=DEFAULT_THRESHOLD, stops=tuple(stops))
    return Intent(Action.CHARGE, confidence=0.95) if station else None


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
        (_CHARGE, Action.CHARGE),
        (_FOLLOW, Action.FOLLOW),
        (_EXPLORE, Action.EXPLORE),
        (_STATUS, Action.STATUS),
        (_LIST, Action.LIST_PLACES),
    ):
        if pattern.match(clause):
            return Intent(action, confidence=0.95)
    if where := _WHERE.match(clause):
        return Intent(Action.WHERE, confidence=0.95, item=where["thing"])
    if sweep := _SWEEP.match(clause):
        place, confidence = match_place(sweep["place"], known_places)
        # Only a place the robot can be sure about: "clean up your act" is no order.
        if place and confidence >= 0.8:
            return Intent(Action.SWEEP, place, confidence)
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


# What may be scheduled: it needs nobody to be there.
_SCHEDULABLE = frozenset(
    {Action.GO_TO, Action.EXPLORE, Action.PATROL, Action.RETURN_HOME, Action.CHARGE}
)


def _scheduled(transcript: str, known_places, threshold, vocabulary) -> Intent | None:
    text = normalise(re.sub(r"\b([ap])\.\s?m\b\.?", r"\1m", transcript.lower()))
    phrase = schedule_phrase.match(text)
    if phrase is None:
        return None
    if not phrase.order:
        return Intent(Action.SCHEDULE, confidence=0.95, item=phrase.when)
    if _NEGATION.search(_strip_filler(phrase.order)):
        return UNKNOWN
    order = parse(phrase.order, known_places, threshold, vocabulary)
    if order.action not in _SCHEDULABLE:
        return UNKNOWN
    return Intent(Action.SCHEDULE, phrase.order, order.confidence, item=phrase.when)


# "Visit A, C and B in the best order": the order is left to the robot.
_BEST_ORDER = re.compile(
    r",?\s*\b(?:in|using|take) (?:the )?(?:best|shortest|quickest|fastest) (?:order|route|way)\b"
    r"|,?\s*\bin any order\b",
    re.IGNORECASE,
)


def parse(
    transcript: str,
    known_places: Sequence[str] = (),
    threshold: float = DEFAULT_THRESHOLD,
    vocabulary: Sequence[str] | None = None,
) -> Intent:
    """As _parse, and a trip of several stops "in the best order" is marked with item "best"."""
    without, asked = _BEST_ORDER.subn(" ", transcript)
    intent = _parse(without, known_places, threshold, vocabulary)
    if asked and intent.action is Action.GO_TO and len(intent.stops) > 1:
        return replace(intent, item=BEST_ORDER)
    return intent


def _parse(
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
    clauses = _clauses(_mended(normalise(transcript), known_places))
    if any(_STOP.search(c) and not _NEGATED_STOP.search(c) for c, _ in clauses):
        return Intent(Action.STOP, confidence=1.0)
    if scheduled := _scheduled(transcript, known_places, threshold, vocabulary):
        return scheduled

    alone = sum(bool(_strip_filler(clause)) for clause, _ in clauses) == 1
    negated = False
    pause: Intent | None = None
    # Something to ask about, or already decided; from there on only holding still counts.
    doubt = _with_charging(clauses, known_places)
    for raw, onwards in clauses:
        clause = _strip_filler(raw)
        if _STAY.match(clause) or _STAY.match(raw):
            return Intent(Action.STOP, confidence=0.9)
        no_patrol = _NO_PATROL.search(raw) and _PATROL.match(clause)
        if no_patrol or _NO_CHARGE.match(clause) or _NO_CHARGE.match(raw):
            negated = True
            continue
        if _NEGATION.search(clause):
            # "do not go" cancels; "do not stop" or "do not forget" mean nothing to us.
            negated = negated or bool(_FORBIDS_MOTION.search(clause))
            continue
        if doubt is None and (several := _several(onwards, known_places, closed)):
            if several.action is not Action.UNKNOWN and several.confidence >= threshold:
                return several
            doubt = several if several.action is Action.UNKNOWN else UNKNOWN
        intent = _parse_clause(clause, known_places, alone)
        if intent is None or intent.confidence < threshold:
            continue
        if (
            closed
            and intent.action in (Action.GO_TO, Action.DELIVER)
            and intent.place
            and not doubt
        ):
            if _canonical(intent.place) not in {_canonical(p) for p in known_places}:
                return Intent(Action.UNKNOWN, intent.place, intent.confidence)
        if intent.action is Action.PAUSE:
            pause = pause or intent
            continue
        if doubt:
            continue
        return intent
    if pause:
        return pause
    if negated:
        # Told what not to do and given no alternative: cancelling is the safe reading.
        return Intent(Action.STOP, confidence=0.8)
    return doubt or UNKNOWN
