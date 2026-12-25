import re
from pathlib import Path

import pytest

from rover_voice.intent import SIGN_NAMES, Action, parse

KNOWN = (
    "area A",
    "area B",
    "area C",
    "area D",
    "loading bay",
    "charging station",
    "packing area",
    "office",
    "coffee corner",
)

GO = Action.GO_TO
STOP = Action.STOP
PAUSE = Action.PAUSE
RESUME = Action.RESUME
HOME = Action.RETURN_HOME
EXPLORE = Action.EXPLORE
STATUS = Action.STATUS
LIST = Action.LIST_PLACES
SAVE = Action.REMEMBER
NONE = Action.UNKNOWN

TABLE = [
    # destinations and natural phrasings
    ("go to area A", GO, "area A"),
    ("Go to Area B.", GO, "area B"),
    ("could you head over to area bee please", GO, "area B"),
    ("take me to the loading bay", GO, "loading bay"),
    ("Hey robot, drive to the charging station now.", GO, "charging station"),
    ("um, can you please navigate to the office", GO, "office"),
    ("I want you to move to area dee", GO, "area D"),
    ("make your way over to the packing area", GO, "packing area"),
    ("lets go to the coffee corner", GO, "coffee corner"),
    ("go back to area A", GO, "area A"),
    ("go to the charger", GO, "charging station"),
    ("head to the loading dock", GO, "loading bay"),
    ("go to the loading bays", GO, "loading bay"),
    ("go to the ofice", GO, "office"),
    ("visit area C", GO, "area C"),
    ("go area B", GO, "area B"),
    ("area B", GO, "area B"),
    ("the loading bay please", GO, "loading bay"),
    # homophones of the area letters
    ("go to area a", GO, "area A"),
    ("go to area ay", GO, "area A"),
    ("go to area hey", GO, "area A"),
    ("go to area be", GO, "area B"),
    ("go to area see", GO, "area C"),
    ("go to area sea", GO, "area C"),
    ("go to area de", GO, "area D"),
    ("go to areab", GO, "area B"),
    ("go to aria C", GO, "area C"),
    ("go to zone D", GO, "area D"),
    ("go to bee", GO, "area B"),
    ("go to area-C", GO, "area C"),
    # unseen but plausible names are kept
    ("go to the kitchen", GO, "kitchen"),
    ("drive to the server room", GO, "server room"),
    ("go to aisle 3", GO, "aisle 3"),
    ("go to area E", GO, "area e"),
    # stop wins over everything
    ("stop", STOP, ""),
    ("Stop!", STOP, ""),
    ("stop stop stop", STOP, ""),
    ("halt", STOP, ""),
    ("cancel that", STOP, ""),
    ("abort the mission", STOP, ""),
    ("wait, stop", STOP, ""),
    ("go to area A, no, stop", STOP, ""),
    ("no stop", STOP, ""),
    ("please stop right there", STOP, ""),
    ("stay there", STOP, ""),
    ("don't move", STOP, ""),
    # negation never moves the robot
    ("don't go to area B", STOP, ""),
    ("do not drive to the office", STOP, ""),
    ("never go to the loading bay", STOP, ""),
    ("no, don't go there", STOP, ""),
    ("don't go to area A, go to area C", GO, "area C"),
    ("do not go to area A go to area C", GO, "area C"),
    ("go to area B, not area A", GO, "area B"),
    ("don't stop", NONE, ""),
    ("don't forget the boxes", NONE, ""),
    # pause and resume
    ("pause", PAUSE, ""),
    ("hold on", PAUSE, ""),
    ("hang on a second", PAUSE, ""),
    ("wait a moment", PAUSE, ""),
    ("resume", RESUME, ""),
    ("carry on", RESUME, ""),
    ("you can carry on now", RESUME, ""),
    ("continue the mission", RESUME, ""),
    ("keep going", RESUME, ""),
    ("wait, go to area B", GO, "area B"),
    # home, exploring, status, places
    ("go back home", HOME, ""),
    ("go home", HOME, ""),
    ("return to base", HOME, ""),
    ("come back", HOME, ""),
    ("go back to where you started", HOME, ""),
    ("explore", EXPLORE, ""),
    ("explore the warehouse", EXPLORE, ""),
    ("start mapping the building", EXPLORE, ""),
    ("have a look around", EXPLORE, ""),
    ("what's your status", STATUS, ""),
    ("status report", STATUS, ""),
    ("where are you going?", STATUS, ""),
    ("how far is it", STATUS, ""),
    ("what are you doing", STATUS, ""),
    ("what places do you know", LIST, ""),
    ("list the places", LIST, ""),
    ("where can you go", LIST, ""),
    # remembering
    ("remember this spot as the coffee corner", SAVE, "coffee corner"),
    ("Remember the spot is the coffee corner", SAVE, "coffee corner"),
    ("Remember this spot is the coffee corner", SAVE, "coffee corner"),
    ("Remember this as dock two.", SAVE, "dock 2"),
    ("save this place as dock 2", SAVE, "dock 2"),
    ("save this location as the break room", SAVE, "break room"),
    ("call this place the tool shed", SAVE, "tool shed"),
    ("this spot is called the workshop", SAVE, "workshop"),
    ("Remember this spot at the coffee corner", SAVE, "coffee corner"),  # misheard "as"
    # conversation and fragments are ignored
    ("", NONE, ""),
    ("you", NONE, ""),
    ("Thank you.", NONE, ""),
    ("Thanks for watching!", NONE, ""),
    ("go to", NONE, ""),
    ("go to area", NONE, ""),
    ("go to sleep", NONE, ""),
    ("go there", NONE, ""),
    ("take me there", NONE, ""),
    ("go to the office and tell them we are late", NONE, ""),
    ("I went to the office yesterday", NONE, ""),
    ("the loading bay was busy this morning", NONE, ""),
    ("my car is parked behind the building", NONE, ""),
    ("can somebody move those pallets", NONE, ""),
    ("A, area B, area D, charging station, office.", NONE, ""),
    ("we should order more boxes before friday", NONE, ""),
    ("did you see the game last night", NONE, ""),
    ("I'm going to lunch", NONE, ""),
]


IDS = [row[0] or "empty" for row in TABLE]


@pytest.mark.parametrize(("text", "action", "place"), TABLE, ids=IDS)
def test_table(text: str, action: Action, place: str) -> None:
    intent = parse(text, KNOWN)
    assert (intent.action, intent.place) == (action, place)


@pytest.mark.parametrize(
    ("text", "place"),
    [
        ("go to area A", "area A"),
        ("go to area bee", "area B"),
        ("go to the loading bay", "loading bay"),
        ("go to the charger", "charging station"),
    ],
)
def test_places_not_seen_yet(text: str, place: str) -> None:
    intent = parse(text)
    assert (intent.action, intent.place) == (GO, place)


def test_known_names_keep_their_spelling() -> None:
    assert parse("go to area a", ["Area A"]).place == "Area A"
    assert parse("go to the coffee corner", ["Coffee Corner"]).place == "Coffee Corner"


def test_letters_are_never_fuzzy_matched() -> None:
    assert parse("go to area C", ["area A", "area B"]).place == "area C"


def test_threshold() -> None:
    assert parse("go to the kitchen").confidence == pytest.approx(0.65)
    assert parse("go to the kitchen", threshold=0.7).action is NONE
    assert parse("stop", threshold=1.0).action is STOP


def test_actions_mirror_the_message_definition() -> None:
    message = Path(__file__).resolve().parents[2] / "rover_interfaces" / "msg" / "VoiceCommand.msg"
    if not message.exists():
        pytest.skip("rover_interfaces sources not next to this package")
    constants = dict(re.findall(r"^uint8 (\w+)=(\d+)", message.read_text(), re.MULTILINE))
    assert {a.name: int(a) for a in Action} == {k: int(v) for k, v in constants.items()}


SIGNS = ("area A", "area B", "area C", "area D", "charging station")


@pytest.mark.parametrize(
    ("text", "place"),
    [("go to the kitchen", "kitchen"), ("go to area E", "area e"), ("go to areas", "areas")],
)
def test_never_moves_for_a_name_outside_the_vocabulary(text: str, place: str) -> None:
    intent = parse(text, ["coffee corner"], vocabulary=SIGNS)
    assert (intent.action, intent.place) == (NONE, place)


def test_vocabulary_and_saved_places_are_both_reachable() -> None:
    assert parse("go to area bee", vocabulary=SIGNS).action is GO
    assert parse("go to the coffee corner", ["coffee corner"], vocabulary=SIGNS).action is GO


@pytest.mark.parametrize("text", ["go to area B or area D", "go to area bee or area dee"])
def test_two_candidates_are_a_question(text: str) -> None:
    intent = parse(text, vocabulary=SIGNS)
    assert (intent.action, intent.place) == (NONE, "area B or area D")


@pytest.mark.parametrize(
    ("text", "place"),
    [
        ("would you mind going to area B", "area B"),
        ("would you mind driving to area C", "area C"),
        ("get yourself to the charger", "charging station"),
        ("off you go to area A", "area A"),
        ("area D is where we want you", "area D"),
    ],
)
def test_idioms_for_going(text: str, place: str) -> None:
    intent = parse(text, vocabulary=SIGNS)
    assert (intent.action, intent.place) == (GO, place)


@pytest.mark.parametrize("text", ["never mind stop", "not there stop", "never mind, halt"])
def test_a_negation_of_something_else_does_not_cancel_a_stop(text: str) -> None:
    assert parse(text).action is Action.STOP


def test_a_choice_of_two_areas_is_not_saved_as_a_name() -> None:
    assert parse("remember this as area B or area D").action is NONE


@pytest.mark.parametrize(
    "text,item,place",
    [
        ("Bring the red box to area B.", "red box", "area B"),
        ("Please take the blue box to area a", "blue box", "area A"),
        ("Pick up the green box and bring it to area C", "green box", "area C"),
        ("Could you fetch the read box, please?", "red box", ""),
        ("Deliver the red box to the charging station", "red box", "charging station"),
        ("Put it down", "", ""),
        ("put the red box down here", "", ""),
    ],
)
def test_deliver(text, item, place):
    intent = parse(text, vocabulary=SIGN_NAMES)
    assert (intent.action, intent.item, intent.place) == (Action.DELIVER, item, place)


def test_deliver_does_not_guess():
    asked = parse("bring the red box to area b or area d", vocabulary=SIGN_NAMES)
    assert (asked.action, asked.place) == (Action.UNKNOWN, "area B or area D")
    unknown = parse("bring the red box to the kitchen", vocabulary=SIGN_NAMES)
    assert (unknown.action, unknown.place) == (Action.UNKNOWN, "kitchen")
    for text in ("the red box is at area b", "do not take the red box to area b", "red box"):
        assert parse(text, vocabulary=SIGN_NAMES).action is not Action.DELIVER
    assert parse("bring the red box to area b, no, stop").action is Action.STOP


def test_the_table_is_a_place():
    intent = parse("go to the pick up table", vocabulary=SIGN_NAMES)
    assert (intent.action, intent.place) == (Action.GO_TO, "pick-up table")
