import pytest

from rover_voice.german import to_english
from rover_voice.german_answers import to_german
from rover_voice.intent import SIGN_NAMES, Action, parse


def understood(german):
    return parse(to_english(german), vocabulary=SIGN_NAMES)


@pytest.mark.parametrize(
    "german, action, place",
    [
        ("Fahr zu Bereich A.", Action.GO_TO, "area A"),
        ("Roboter, fahr bitte zur Ladestation", Action.GO_TO, "charging station"),
        ("Geh in den Bereich C", Action.GO_TO, "area C"),
        ("Erkunde das Lager.", Action.EXPLORE, ""),
        ("Erkundet das Lager.", Action.EXPLORE, ""),
        ("Fahr zu Bereich H.", Action.GO_TO, "area A"),
        ("Folge mir.", Action.FOLLOW, ""),
        ("Komm zurück nach Hause.", Action.RETURN_HOME, ""),
        ("Fahr nach Hause", Action.RETURN_HOME, ""),
        ("Lade dich auf", Action.CHARGE, ""),
        ("Pause.", Action.PAUSE, ""),
        ("Mach weiter.", Action.RESUME, ""),
        ("Wie ist dein Status?", Action.STATUS, ""),
        ("Welche Orte kennst du?", Action.LIST_PLACES, ""),
        ("Bring die rote Kiste zu Bereich B.", Action.DELIVER, "area B"),
        ("Merk dir diesen Ort als Küche.", Action.REMEMBER, "kueche"),
    ],
)
def test_german_commands_reach_the_parser(german, action, place):
    intent = understood(german)
    assert (intent.action, intent.place) == (action, place)


def test_several_places_patrol_and_items():
    assert understood("Fahr zu Bereich A und dann zu Bereich C").stops == ("area A", "area C")
    assert understood("Fahr zu Bereich A und Bereich C").stops == ("area A", "area C")
    patrol = understood("Patrouilliere zwischen Bereich A und Bereich C.")
    assert (patrol.action, patrol.stops) == (Action.PATROL, ("area A", "area C"))
    where = understood("Wo sind die Handschuhe?")
    assert (where.action, where.item) == (Action.WHERE, "gloves")


@pytest.mark.parametrize(
    "german",
    ["Stopp!", "Halt!", "Halt an.", "Stopp, bleib stehen.", "Shop.", "Fahr nicht zu Bereich A."],
)
def test_stopping(german):
    assert understood(german).action is Action.STOP


@pytest.mark.parametrize(
    "german",
    [
        "Ich war gestern in Bereich A.",
        "Kannst du mir sagen, ob wir heute noch zu Bereich A müssen?",
        "Das ist nicht gut.",
        "Пауза.",
        "Wo zur Ladestation",
        "",
    ],
)
def test_talk_does_not_move_the_robot(german):
    assert understood(german).action is Action.UNKNOWN


@pytest.mark.parametrize(
    "english, german",
    [
        ("Heading to area A.", "Ich fahre zu Bereich A."),
        ("Did you mean I should go to area A?", "Meintest du, ich soll zu Bereich A fahren?"),
        ("Did you mean I should go home?", "Meintest du, ich soll zum Start fahren?"),
        (
            "I haven't seen area B yet. I'll look for it.",
            "Ich habe Bereich B noch nicht gesehen. Ich suche danach.",
        ),
        ("I know area A, area B and home.", "Ich kenne Bereich A, Bereich B und zu Hause."),
        (
            "My battery is low, at 18 percent. Going to charge.",
            "Mein Akku ist schwach, 18 Prozent. Ich fahre zum Laden.",
        ),
        (
            "Following the person on the left, two metres away.",
            "Ich folge der Person links, zwei Meter entfernt.",
        ),
        (
            "I'm on my way to area A, about 5 metres to go.",
            "Ich bin unterwegs: Bereich A, noch etwa 5 Meter.",
        ),
        (
            "There is no room for the red box on this side of area B. I'll try the other side.",
            "Für die rote Kiste ist auf dieser Seite von Bereich B kein Platz. "
            "Ich versuche die andere Seite.",
        ),
        ("The gloves are 7 metres from area D.", "Handschuhe: 7 Meter entfernt von Bereich D."),
    ],
)
def test_answers_in_german(english, german):
    assert to_german(english) == german


@pytest.mark.parametrize(
    "text",
    [
        "Bring alle Kisten zu Bereich B.",
        "Stell alle Kisten in Bereich B",
        "Bringe alles zu Bereich B",
    ],
)
def test_all_the_boxes(text):
    intent = understood(text)
    assert (intent.action, intent.item, intent.place) == (Action.DELIVER, "all", "area B")


@pytest.mark.parametrize(
    "english",
    [
        "The table is empty. I took 1 box to area B.",
        "The table is empty. I took 12 boxes to area B.",
        "There is no box on the table.",
        "I leave out 4 places there, my arm doesn't reach them.",
        "I leave out 1 place there, my arm doesn't reach it.",
        "Sorry, the area is full. I keep the red box for now.",
        "Sorry, the area is full, as far as my arm gets there. I keep the red box for now.",
        "Sorry, a box of this size would be in the way of a pile that isn't finished. "
        "I keep the red box for now.",
        "Sorry, I can't see whether there is room. I keep the red box for now.",
        "Where should I take the boxes?",
    ],
)
def test_everything_about_many_boxes_in_german(english):
    assert to_german(english)


def test_no_half_translation():
    assert to_german("Stopping. Something nobody wrote German for.") is None
