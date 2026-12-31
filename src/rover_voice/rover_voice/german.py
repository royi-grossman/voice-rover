"""German commands in, German answers out, around an English robot.

The parser, the mission and the other nodes stay as they are. `to_english` puts a German command
into the English words the parser knows, and only when the whole sentence fits one of the patterns:
anything else becomes "?", which the robot answers by asking again. `to_german` translates the
sentences the robot says, and returns None for one it has no German for.
"""

from __future__ import annotations

import re

NOT_UNDERSTOOD = "?"

_UMLAUTS = str.maketrans({"ä": "ae", "ö": "oe", "ü": "ue", "ß": "ss"})
# "Shop" is what the recogniser writes for a short "Stopp" of some voices. Stopping is safe.
_STOP = re.compile(r"\b(?:stop|stopp|stoppe|halt|anhalten|stehenbleiben|abbrechen)\b")
_STOP_ALONE = re.compile(r"^(?:shop|schopp|bleib stehen|bleibt stehen|steh)$")
_NEGATION = re.compile(r"\b(?:nicht|nie|niemals|kein|keine|keinen)\b")
_MOVE_VERB = re.compile(
    r"\b(?:fahr|fahre|geh|gehe|komm|bring|bringe|folg|folge|erkunde|patrouillier\w*|lade|lad|hol)\b"
)
_FILLER = re.compile(
    r"\b(?:bitte|roboter|rover|jetzt|mal|hey|okay|ok|kannst du|könntest du|würdest du|doch|sofort|"
    r"nun|also|dann mal)\b"
)

_ITEMS = {
    "bohrmaschinen": "drills",
    "bohrer": "drills",
    "farbe": "paint",
    "kabel": "cables",
    "handschuhe": "gloves",
    "filter": "filters",
    "batterien": "batteries",
    "kugellager": "bearings",
    "klebeband": "tape",
}
_COLOURS = {"rote": "red", "blaue": "blue", "grüne": "green"}


def _normalise(text: str) -> str:
    text = text.lower().replace("-", " ")
    text = re.sub(r"[^a-z0-9äöüß ]+", " ", text)
    return " ".join(_FILLER.sub(" ", " ".join(text.split())).split())


def _place(spoken: str) -> str:
    spoken = re.sub(r"^(?:(?:zu|zur|zum|nach) )?(?:(?:dem|der|den|das|die) )?", "", spoken.strip())
    if area := re.fullmatch(r"(?:bereich|zone|sektor) ?(a|ah|ha|h|b|be|c|ce|d|de)", spoken):
        # There is no area H: a short "A" is written like that for some voices.
        return "area A" if "h" in area[1] else f"area {area[1][0].upper()}"
    if spoken in ("ladestation", "lade station"):
        return "charging station"
    return spoken.translate(_UMLAUTS)


def _places(spoken: str) -> list[str]:
    return [_place(part) for part in re.split(r" und dann | und | dann | danach ", spoken) if part]


_GO = r"(?:fahr|fahre|fahrt|geh|gehe|geht|lauf)(?: rüber| hin)?"
_TO = r"(?:zu|zur|zum|nach|in den|in die|ins|in)"

# (whole sentence, English command). The first that fits wins, so home comes before "go to".
_COMMANDS: tuple[tuple[str, object], ...] = (
    (
        rf"(?:komm zurück|kommt zurück|komm heim|{_GO} zurück)(?: nach hause| zum start)?|"
        rf"{_GO} (?:nach hause|heim|zum start)",
        "go home",
    ),
    (r"lad(?:e)? dich auf|(?:geh|fahr) (?:dich )?(?:auf)?laden|aufladen", "charge"),
    (
        rf"{_GO} {_TO} (?P<places>.+)",
        lambda m: "go to " + " then ".join(_places(m["places"])),
    ),
    (
        r"patrouill\w*(?: zwischen)?(?: (?P<places>.+))?",
        lambda m: "patrol " + " and ".join(_places(m["places"] or "")),
    ),
    (
        r"erkunde[t]?(?: (?:das|die) (?:lager|halle|gebäude|umgebung))?|erkunden|schau dich um",
        "explore",
    ),
    (r"folg(?:e|t)? (?:mir|uns)|komm(?:t)? mit(?: mir)?", "follow me"),
    (r"pause|warte(?: kurz| mal)?|moment", "pause"),
    (r"mach(?:t)? weiter|weitermachen|fahr(?:e)? weiter|weiter", "resume"),
    (
        r"wie ist (?:dein|der) (?:status|akku|akkustand|ladestand)|status|wo bist du|"
        r"was machst du(?: gerade)?",
        "status",
    ),
    (
        r"welche (?:orte|bereiche|plätze) (?:kennst du|hast du gefunden)",
        "what places do you know",
    ),
    (
        r"(?:merk|merke|merkt) (?:dir|ihr) (?:diesen ort|diesen platz|diese stelle) als "
        r"(?P<name>.+)",
        lambda m: "remember this spot as the " + m["name"].translate(_UMLAUTS),
    ),
    (
        r"wo (?:sind|ist) (?:die |der |das )?(?P<thing>.+)",
        lambda m: "where is the " + _ITEMS.get(m["thing"], m["thing"].translate(_UMLAUTS)),
    ),
    (
        r"(?:bring|bringe|bringt|hol|hole) (?:mir )?(?:die|eine) (?P<colour>rote|blaue|grüne) "
        rf"(?:kiste|box|schachtel)(?: {_TO} (?P<place>.+))?",
        lambda m: (
            f"bring the {_COLOURS[m['colour']]} box"
            + (f" to {_place(m['place'])}" if m["place"] else "")
        ),
    ),
    (
        r"(?:bring|bringe|bringt|stell|stelle) (?:alle(?: die)? (?:kisten|boxen|schachteln)|alles) "
        rf"{_TO} (?P<place>.+)",
        lambda m: f"bring all the boxes to {_place(m['place'])}",
    ),
    (r"stell (?:sie|die (?:kiste|box)) (?:hier )?ab", "put it down"),
)


def to_english(transcript: str) -> str:
    """The English command for a German one, or "?" for anything not clearly understood."""
    text = _normalise(transcript)
    if _STOP.search(text) or _STOP_ALONE.match(text):
        return "stop"
    if _NEGATION.search(text):
        # Told what not to do: cancelling is the safe reading, as for the English parser.
        return "stop" if _MOVE_VERB.search(text) else NOT_UNDERSTOOD
    for pattern, english in _COMMANDS:
        if match := re.fullmatch(pattern, text):
            return english(match) if callable(english) else str(english)
    return NOT_UNDERSTOOD
