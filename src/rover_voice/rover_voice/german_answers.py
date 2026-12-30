"""The robot's sentences in German. A sentence without a pattern here stays untranslated."""

from __future__ import annotations

import re

_NAMES = {
    "charging station": "die Ladestation",
    "home": "zu Hause",
    "drills": "Bohrmaschinen",
    "paint": "Farbe",
    "cables": "Kabel",
    "gloves": "Handschuhe",
    "filters": "Filter",
    "batteries": "Batterien",
    "bearings": "Kugellager",
    "tape": "Klebeband",
    "red box": "rote Kiste",
    "blue box": "blaue Kiste",
    "green box": "grüne Kiste",
    "one": "einen",
    "two": "zwei",
    "three": "drei",
    "four": "vier",
    "five": "fünf",
}


def _name(english: str) -> str:
    area = re.fullmatch(r"area ([A-Za-z])", english)
    return f"Bereich {area[1].upper()}" if area else _NAMES.get(english, english)


def _list(english: str) -> str:
    """ "area A, area B and area C", also joined by ", then "."""
    parts = re.split(r"(, then | and |, )", english)
    joints = {", then ": ", dann ", " and ": " und ", ", ": ", "}
    return "".join(joints.get(part) or _name(part) for part in parts)


def _side(english: str) -> str:
    where = re.fullmatch(r"(ahead|on the left|on the right), (\w+) metres? away", english)
    if not where:
        return english
    side = {"ahead": "vor mir", "on the left": "links", "on the right": "rechts"}[where[1]]
    metres = "einen Meter" if where[2] == "one" else f"{_NAMES.get(where[2], where[2])} Meter"
    return f"{side}, {metres} entfernt"


# (English sentence, German). A group is put in as a name, or as named by its group name:
# "list" for several names, "side" for where a person is, "raw" as it is.
_SENTENCES: tuple[tuple[str, str], ...] = (
    (r"Sorry, I didn't catch that\.", "Entschuldigung, das habe ich nicht verstanden."),
    (r"Could you say it again\?", "Sag es bitte noch einmal."),
    (r"Did you say (.+)\?", "Hast du {0} gesagt?"),
    (r"Did you mean I should go home\?", "Meintest du, ich soll zum Start fahren?"),
    (r"Did you mean I should go to (.+)\?", "Meintest du, ich soll zu {0} fahren?"),
    (r"I don't know a place called (.+)\.", "Ich kenne keinen Ort namens {0}."),
    (r"Where should I go\?", "Wohin soll ich fahren?"),
    (r"What should I call this place\?", "Wie soll dieser Ort heißen?"),
    (r"Stopping\.", "Ich halte an."),
    (r"I don't know where I started yet\.", "Ich weiß noch nicht, wo ich gestartet bin."),
    (r"I need at least two places to patrol\.", "Zum Patrouillieren brauche ich zwei Orte."),
    (r"Patrolling (?P<list>.+)\.", "Ich patrouilliere: {list}."),
    (r"Okay, (?P<list>.+, then .+)\.", "Gut: {list}."),
    (r"Okay, exploring\.", "Gut, ich erkunde das Lager."),
    (r"Heading home\.", "Ich fahre nach Hause."),
    (r"Heading to (.+)\.", "Ich fahre zu {0}."),
    (r"I haven't seen (.+) yet\.", "Ich habe {0} noch nicht gesehen."),
    (r"I'll look for it\.", "Ich suche danach."),
    (r"I'm already exploring\.", "Ich erkunde schon."),
    (r"I'm already on it\.", "Ich bin schon dabei."),
    (r"I don't know of a charging station\.", "Ich kenne keine Ladestation."),
    (r"I'm already on the charger\.", "Ich stehe schon an der Ladestation."),
    (r"I'm on the charger\.", "Ich stehe an der Ladestation."),
    (r"Going to charge\.", "Ich fahre zum Laden."),
    (r"I'm already paused\.", "Ich mache schon Pause."),
    (
        r"Okay, I'll stay here until you tell me to carry on\.",
        "Gut, ich bleibe hier, bis du weiter sagst.",
    ),
    (r"There's nothing to pause\.", "Es gibt nichts anzuhalten."),
    (r"Pausing\.", "Ich mache Pause."),
    (r"Carrying on\.", "Ich mache weiter."),
    (r"There's nothing to resume\.", "Es gibt nichts fortzusetzen."),
    (r"I'm waiting for you\.", "Ich warte auf dich."),
    (r"I don't know any places yet\.", "Ich kenne noch keine Orte."),
    (r"I know (?P<list>.+)\.", "Ich kenne {list}."),
    (r"I also found (?P<list>.+)\.", "Außerdem gefunden: {list}."),
    (r"I found (?P<list>.+)\.", "Gefunden: {list}."),
    (r"Found (.+)\.", "{0} gefunden."),
    (r"Heading there now\.", "Ich fahre jetzt hin."),
    (r"I've arrived at (.+)\.", "Ich bin angekommen: {0}."),
    (r"I'm back where I started\.", "Ich bin wieder am Start."),
    (r"I hit a snag\.", "Etwas ist schiefgegangen."),
    (r"That didn't work\.", "Das hat nicht geklappt."),
    (r"Trying again\.", "Ich versuche es noch einmal."),
    (r"Sorry, I can't get (?:to )?(.+)\.", "Entschuldigung, ich komme nicht zu {0}."),
    (r"The way seems to be blocked\.", "Der Weg scheint versperrt zu sein."),
    (r"I've finished exploring\.", "Ich habe alles erkundet."),
    (r"Got it\.", "Verstanden."),
    (r"This is (.+)\.", "Das ist {0}."),
    (r"Sorry, I couldn't save (.+)\.", "Entschuldigung, ich konnte {0} nicht speichern."),
    (r"I'm on my way (?:to )?([^,]+)\.", "Ich bin unterwegs: {0}."),
    (
        r"I'm on my way (?:to )?([^,]+), about (?P<raw>\d+) metres to go\.",
        "Ich bin unterwegs: {0}, noch etwa {raw} Meter.",
    ),
    (r"I'm exploring the building\.", "Ich erkunde das Gebäude."),
    (r"I'm looking for (.+)\.", "Ich suche {0}."),
    (r"I'm done\.", "Ich bin fertig."),
    (r"I'm at (.+)\.", "Ich bin hier: {0}."),
    (r"I'm charging\.", "Ich lade."),
    (r"I'm fully charged\.", "Ich bin voll geladen."),
    (r"My battery is at (?P<raw>\d+) percent\.", "Mein Akku steht bei {raw} Prozent."),
    (
        r"My battery is low, at (?P<raw>\d+) percent\.",
        "Mein Akku ist schwach, {raw} Prozent.",
    ),
    (r"I don't see anybody in front of me\.", "Ich sehe niemanden vor mir."),
    (r"Following the person (?P<side>.+)\.", "Ich folge der Person {side}."),
    (r"I'm following the person (?P<side>.+)\.", "Ich folge der Person {side}."),
    (r"I've lost sight of the person\.", "Ich habe die Person aus den Augen verloren."),
    (r"I'll go and look\.", "Ich schaue nach."),
    (r"There you are\.", "Da bist du."),
    (r"Following again\.", "Ich folge wieder."),
    (
        r"I can't find the person any more, so I've stopped\.",
        "Ich finde die Person nicht mehr und habe angehalten.",
    ),
    (r"Say follow me when I can see you\.", "Sag folge mir, wenn ich dich sehen kann."),
    (r"Sorry, I can't keep up\.", "Entschuldigung, ich komme nicht hinterher."),
    (r"I have not seen the (.+) yet\.", "{0} habe ich noch nicht gesehen."),
    (r"The (.+?) (?:is|are) marked on the map\.", "{0}: auf der Karte markiert."),
    (
        r"The (.+?) (?:is|are) (?P<raw>\d+) metres? from (.+)\.",
        "{0}: {raw} Meter entfernt von {1}.",
    ),
    (r"The (.+?) (?:is|are) at (.+)\.", "{0}: bei {1}."),
    (r"I don't keep track of (.+)\.", "{0} führe ich nicht."),
    (r"(.+) is marked on the map\.", "{0} ist auf der Karte markiert."),
    (r"Something has changed at (.+)\.", "Bei {0} hat sich etwas verändert."),
    (r"I don't have an arm for that\.", "Dafür habe ich keinen Arm."),
    (r"I'm not holding anything\.", "Ich halte nichts."),
    (r"Putting it down\.", "Ich stelle sie ab."),
    (r"Getting the (.+)\.", "Ich hole die {0}."),
    (r"I have the (.+) and take it to (.+)\.", "Ich habe die {0} und bringe sie zu {1}."),
    (r"I have the (.+) and look for (.+) now\.", "Ich habe die {0} und suche jetzt {1}."),
    (r"I have the (.+)\.", "Ich habe die {0}."),
    (r"Where should I take it\?", "Wohin damit?"),
    (r"The (.+) is at (.+)\.", "Die {0} ist bei {1}."),
    (r"Sorry, I dropped the (.+)\.", "Entschuldigung, die {0} ist mir heruntergefallen."),
    (r"Sorry, I don't see the (.+) here\.", "Entschuldigung, ich sehe hier keine {0}."),
    (
        r"There is no room for the (.+) on this side of (.+)\.",
        "Für die {0} ist auf dieser Seite von {1} kein Platz.",
    ),
    (r"I can't get to (.+) from this side\.", "Von dieser Seite komme ich nicht zu {0}."),
    (r"I'll try the other side\.", "Ich versuche die andere Seite."),
    (r"Sorry, there is no room to put it down\.", "Entschuldigung, dort ist kein Platz mehr."),
    (r"There is no box on the table\.", "Auf dem Tisch steht keine Kiste."),
    (r"Where should I take the boxes\?", "Wohin mit den Kisten?"),
    (r"The table is empty\.", "Der Tisch ist leer."),
    (r"I took 1 box to (.+)\.", "Ich habe eine Kiste zu {0} gebracht."),
    (r"I took (\d+) boxes to (.+)\.", "Ich habe {0} Kisten zu {1} gebracht."),
    (
        r"I leave out (\d+) places? there, my arm doesn't reach (?:it|them)\.",
        "{0} Plätze lasse ich dort aus, mein Arm reicht nicht hin.",
    ),
    (r"Sorry, the area is full\.", "Entschuldigung, der Bereich ist voll."),
    (
        r"Sorry, the area is full, as far as my arm gets there\.",
        "Entschuldigung, der Bereich ist voll, so weit mein Arm reicht.",
    ),
    (
        r"Sorry, a box of this size would be in the way of a pile that isn't finished\.",
        "Entschuldigung, eine Kiste dieser Größe stünde vor einem Stapel, der nicht fertig ist.",
    ),
    (
        r"Sorry, I can't see whether there is room\.",
        "Entschuldigung, ich sehe nicht, ob dort Platz ist.",
    ),
    (r"I keep the (.+) for now\.", "Ich behalte die {0} vorerst."),
    (r"Sorry, I can't see the table\.", "Entschuldigung, ich sehe den Tisch nicht."),
)


def _sentence(english: str) -> str | None:
    for pattern, german in _SENTENCES:
        match = re.fullmatch(pattern, english)
        if not match:
            continue
        named = {}
        by_index = []
        groups = {index: name for name, index in match.re.groupindex.items()}
        for index, value in enumerate(match.groups(), start=1):
            kind = groups.get(index)
            if kind is None:
                by_index.append(_name(value))
            else:
                named[kind] = {"list": _list, "side": _side, "raw": str}[kind](value)
        said = german.format(*by_index, **named)
        return said[0].upper() + said[1:]
    return None


def to_german(english: str) -> str | None:
    """All sentences in German, or None if one of them is not known: no half translations."""
    said = [_sentence(part) for part in re.split(r"(?<=[.?!]) ", english.strip())]
    return None if None in said else " ".join(said)
