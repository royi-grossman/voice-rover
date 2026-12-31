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
CHARGE = Action.CHARGE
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
    ("go to area E", GO, "area E"),
    ("go to area ee", GO, "area E"),
    ("drive to area eff please", GO, "area F"),
    ("take me to area F", GO, "area F"),
    ("go to area gee", GO, "area G"),
    ("go to zone G", GO, "area G"),
    ("go to area aitch", GO, "area H"),
    ("head over to area haitch", GO, "area H"),
    ("go to h", GO, "area H"),
    # unseen but plausible names are kept
    ("go to the kitchen", GO, "kitchen"),
    ("drive to the server room", GO, "server room"),
    ("go to aisle 3", GO, "aisle 3"),
    ("go to area K", GO, "area k"),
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
    # charging, as opposed to driving to the station
    ("go charge", CHARGE, ""),
    ("Charge yourself.", CHARGE, ""),
    ("robot, please go and charge yourself now", CHARGE, ""),
    ("go charge your battery", CHARGE, ""),
    ("go back to charge", CHARGE, ""),
    ("recharge", CHARGE, ""),
    ("you should recharge your batteries", CHARGE, ""),
    ("get yourself charged", CHARGE, ""),
    ("go and get a charge", CHARGE, ""),
    ("dock yourself", CHARGE, ""),
    ("plug yourself in", CHARGE, ""),
    ("go to the charging station", GO, "charging station"),
    ("don't go charge", STOP, ""),
    # The robot also goes to charge by itself: this calls it off.
    ("don't charge", STOP, ""),
    ("do not charge yourself", STOP, ""),
    ("no, don't recharge now", STOP, ""),
    ("you don't need to charge", STOP, ""),
    ("no need to charge", STOP, ""),
    ("I don't want you to charge", STOP, ""),
    ("don't dock", STOP, ""),
    ("don't charge, go to area B", GO, "area B"),
    ("do not charge my phone", NONE, ""),
    ("don't forget to charge", NONE, ""),
    # Scraps of a sentence.
    ("dock", NONE, ""),
    ("Charged.", NONE, ""),
    ("charging", NONE, ""),
    ("plug", NONE, ""),
    ("go dock", CHARGE, ""),
    ("start charging", CHARGE, ""),
    ("plug in", NONE, ""),
    ("go charge, no, stop", STOP, ""),
    ("who is in charge here", NONE, ""),
    ("I need to charge my phone", NONE, ""),
    ("there is no charge for the delivery", NONE, ""),
    ("dock two is full", NONE, ""),
    ("how much battery do you have left", STATUS, ""),
    ("what's your battery level", STATUS, ""),
    ("are you charging", STATUS, ""),
    ("that forklift needs a new battery", NONE, ""),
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


SIGNS = SIGN_NAMES


@pytest.mark.parametrize(
    ("text", "place"),
    [("go to the kitchen", "kitchen"), ("go to area K", "area k"), ("go to areas", "areas")],
)
def test_never_moves_for_a_name_outside_the_vocabulary(text: str, place: str) -> None:
    intent = parse(text, ["coffee corner"], vocabulary=SIGNS)
    assert (intent.action, intent.place) == (NONE, place)


@pytest.mark.parametrize("name", SIGN_NAMES)
def test_every_sign_can_be_asked_for_before_it_was_seen(name: str) -> None:
    intent = parse(f"go to {name}", vocabulary=SIGNS)
    assert (intent.action, intent.place) == (GO, name)


@pytest.mark.parametrize("letter", "BCDEFGH")
def test_areas_that_sound_alike_are_never_swapped(letter: str) -> None:
    """The letters rhyme: one that is not on any known sign must not end up at another."""
    others = [name for name in SIGN_NAMES if name != f"area {letter}"]
    intent = parse(f"go to area {letter}", others, vocabulary=others)
    assert (intent.action, intent.place) == (NONE, f"area {letter}")


def test_the_sign_names_match_the_tag_table_of_the_place_registry() -> None:
    table = Path(__file__).parents[2] / "rover_places/config/places.yaml"
    names = re.search(r"tags\.names: \[(.+?)\]", table.read_text(), re.DOTALL)[1]
    assert tuple(re.findall(r'"([^"]+)"', names)) == SIGN_NAMES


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
    "text",
    [
        "follow me",
        "Hey robot, follow me please.",
        "could you follow that person",
        "follow the person in front of you",
        "follow him",
        "start following me",
        "follow the man over there",
        "come with me",
        "stay behind me",
        "follow me to the office",
    ],
)
def test_following(text: str) -> None:
    intent = parse(text, KNOWN)
    assert (intent.action, intent.place) == (Action.FOLLOW, "")
    assert intent.confidence >= 0.6


@pytest.mark.parametrize(
    "text", ["stop following", "stop following me", "do not follow me", "don't follow that person"]
)
def test_no_longer_following(text: str) -> None:
    assert parse(text, KNOWN).action is STOP


@pytest.mark.parametrize(
    "text", ["did you follow me", "I follow", "follow", "follow the rules", "he followed me home"]
)
def test_talk_about_following_does_not_move_the_robot(text: str) -> None:
    assert parse(text, KNOWN).action is NONE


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
        ("Put all the boxes in area B.", "all", "area B"),
        ("Bring all boxes to area bee", "all", "area B"),
        ("Please take every box to area A", "all", "area A"),
        ("Move all of the boxes from the table to area C", "all", "area C"),
        ("Bring everything to area B", "all", "area B"),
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


PATROL = Action.PATROL
SAVED = ("home", "area A", "coffee corner", "pick and pack")


@pytest.mark.parametrize(
    ("text", "stops"),
    [
        ("go to area A and then area C", "area A, area C"),
        ("Go to area A, then area C.", "area A, area C"),
        ("Go to area A. Then go to area C.", "area A, area C"),
        ("go to area A and C", "area A, area C"),
        ("go to areas D, B, and A", "area D, area B, area A"),
        ("could you go to area bee and after that to area dee please", "area B, area D"),
        ("take me to the coffee corner and then to the charger", "coffee corner, charging station"),
        ("visit area A, area B and area A", "area A, area B, area A"),
        ("go to area A, please, and area C. Thank you.", "area A, area C"),
        ("go to area A and area C and then come back", "area A, area C, home"),
        ("go to area B, then area D, then home", "area B, area D, home"),
        ("go home and then go to area A", "home, area A"),
        ("don't go to area A, go to area B and area C", "area B, area C"),
        ("go to pick and pack and area A", "pick and pack, area A"),
    ],
)
def test_several_places_are_visited_in_the_order_they_were_said(text: str, stops: str) -> None:
    intent = parse(text, SAVED, vocabulary=SIGNS)
    assert (intent.action, ", ".join(intent.stops)) == (GO, stops)
    assert intent.place == intent.stops[0]


@pytest.mark.parametrize(
    ("text", "stops"),
    [
        ("patrol areas A, B and D", ("area A", "area B", "area D")),
        ("Patrol area A, area B and area D.", ("area A", "area B", "area D")),
        ("please patrol between area A and the charging station", ("area A", "charging station")),
        ("patrol", ()),
        ("start patrolling", ()),
        ("go on patrol", ()),
        ("patrol the warehouse", ()),
        ("patrol all known areas", ()),
    ],
)
def test_patrol(text: str, stops: tuple[str, ...]) -> None:
    intent = parse(text, SAVED, vocabulary=SIGNS)
    assert (intent.action, intent.stops) == (PATROL, stops)
    assert intent.place == (stops[0] if stops else "")


@pytest.mark.parametrize(
    ("text", "place"),
    [
        # a name nobody knows, wherever it stands in the list
        ("go to the kitchen and area A", "kitchen"),
        ("go to area A, the kitchen and area C", "kitchen"),
        ("go to area A and then the kitchen", "kitchen"),
        ("go to area A, area K", "area k"),
        ("go to area A, the kitchen", "kitchen"),
        ("patrol area A, the kitchen and area B", "kitchen"),
        # a choice
        ("go to area A and area B or area D", "area B or area D"),
        ("patrol area B or area D", "area B or area D"),
        # letters are not guessed
        ("go to area A and see", ""),
        ("go to area C and a", ""),
        ("patrol area", ""),
        # cut off, taken back or followed by something else
        ("go to area A and area C and", ""),
        ("go to area A and area C and tell them we are late", ""),
        ("go to area A and area C, no, area B", ""),
        ("go to area A and area C, go home", ""),
        ("patrol areas A and B, then go home", ""),
        ("patrol all areas except area B", ""),
        ("patrol all areas but not area B", ""),
    ],
)
def test_a_doubtful_list_is_a_question(text: str, place: str) -> None:
    intent = parse(text, SAVED, vocabulary=SIGNS)
    assert (intent.action, intent.place, intent.stops) == (NONE, place, ())


@pytest.mark.parametrize(
    "text",
    [
        "go to area A, stop, area C",
        "go to area A and then stop",
        "patrol areas A and B until I say stop",
        "stop patrolling",
        "don't patrol",
        "don't go to area A and area C",
    ],
)
def test_stop_wins_over_a_list(text: str) -> None:
    assert parse(text, SAVED, vocabulary=SIGNS).action is STOP


@pytest.mark.parametrize(
    ("text", "action", "place"),
    [
        ("go to area A, no, area C", GO, "area A"),
        ("go to area B, not area A", GO, "area B"),
        ("go to area A, good robot", GO, "area A"),
        ("go to area A, then explore", GO, "area A"),
        ("go to pick and pack", GO, "pick and pack"),
        ("pause the patrol", PAUSE, ""),
        ("keep patrolling", RESUME, ""),
        ("continue the patrol", RESUME, ""),
    ],
)
def test_a_single_place_is_not_a_list(text: str, action: Action, place: str) -> None:
    intent = parse(text, SAVED, vocabulary=SIGNS)
    assert (intent.action, intent.place, intent.stops) == (action, place, ())


@pytest.mark.parametrize(
    "text",
    [
        "no patrol",
        "okay, no patrol tonight",
        "no more patrolling",
        "don't keep patrolling",
        "finish the patrol",
    ],
)
def test_calling_off_a_patrol_never_starts_one(text: str) -> None:
    assert parse(text, SAVED, vocabulary=SIGNS).action is STOP


def test_not_stopping_a_patrol_is_not_a_stop() -> None:
    assert parse("don't stop patrolling", SAVED, vocabulary=SIGNS).action is NONE
    assert parse("no, patrol areas A and B", SAVED, vocabulary=SIGNS).action is PATROL


@pytest.mark.parametrize(
    ("text", "action"),
    [
        ("go to area A and area B, stay here", STOP),
        ("patrol areas A and B, stay here", STOP),
        ("patrol areas A and B, don't go to area C", STOP),
        ("don't go to area A, go to area B and the kitchen", STOP),
        ("go to area A and area B, wait", PAUSE),
        ("wait, go to area A and the kitchen", PAUSE),
    ],
)
def test_a_doubtful_list_does_not_hide_a_request_to_hold_still(text: str, action: Action) -> None:
    assert parse(text, SAVED, vocabulary=SIGNS).action is action


@pytest.mark.parametrize(
    "text",
    [
        "go to area A, B or C",
        "go to area A, or area B",
        "go to area A, area B but not area C",
        "go to area A and area B. Forget it.",
    ],
)
def test_a_choice_or_correction_at_the_end_of_a_list_is_a_question(text: str) -> None:
    assert parse(text, SAVED, vocabulary=SIGNS).action is NONE


@pytest.mark.parametrize(
    ("text", "stops"),
    [
        ("go to area A, then charge", ("area A", "charge")),
        ("charge, then go to area B", ("charge", "area B")),
        ("charge and go to area B", ("charge", "area B")),
        ("go to area A and B and charge yourself, please", ("area A", "charge")),
        ("go and charge, then area B", ("charge", "area B")),
        ("go to area A. Then recharge.", ("area A", "charge")),
        ("go home and charge", ("home", "charge")),
        ("charge, then patrol", ("charge", "patrol")),
        ("patrol areas A and B, then charge", ("patrol", "charge")),
        ("explore and charge", ("explore", "charge")),
        ("carry on with the patrol, then charge", ("resume", "charge")),
        ("go to the kitchen and charge", ("kitchen", "charge")),
        ("follow me, then charge", ("follow", "charge")),
    ],
)
def test_charging_and_another_order_in_one_sentence_do_neither(
    text: str, stops: tuple[str, ...]
) -> None:
    for vocabulary in (None, SIGNS):
        intent = parse(text, SAVED, vocabulary=vocabulary)
        assert (intent.action, intent.place, intent.stops) == (NONE, "", stops)


@pytest.mark.parametrize(
    ("text", "action", "place"),
    [
        ("go to the charger and charge yourself", CHARGE, ""),
        ("go to the charging station, then charge", CHARGE, ""),
        ("don't go to area A, go charge", CHARGE, ""),
        ("don't charge, go to area A", GO, "area A"),
        ("go to area A but don't charge", GO, "area A"),
        ("don't go to area A and charge", STOP, ""),
        ("go to area A, then charge, stop", STOP, ""),
        ("go to area A, then charge. Wait.", PAUSE, ""),
        ("charge, then stay here", CHARGE, ""),
        ("go on with the patrol", RESUME, ""),
    ],
)
def test_what_only_looks_like_charging_and_another_order(
    text: str, action: Action, place: str
) -> None:
    intent = parse(text, SAVED, vocabulary=SIGNS)
    assert (intent.action, intent.place) == (action, place)


def test_a_saved_name_with_punctuation_does_not_break_lists() -> None:
    places = (*SAVED, "what??? and why")
    assert parse("go to area A and area B", places).stops == ("area A", "area B")


def test_a_delivery_is_not_mixed_with_other_orders():
    for text in (
        "bring the red box to area b and then charge",
        "bring the red box to area a and area b",
    ):
        intent = parse(text, vocabulary=SIGN_NAMES)
        assert intent.action not in (Action.GO_TO, Action.PATROL, Action.CHARGE), intent


@pytest.mark.parametrize(
    ("said", "thing"),
    [
        ("where is the drill", "drill"),
        ("Where are the batteries?", "batteries"),
        ("where can I find the tape", "tape"),
        ("do you know where the paint is", "paint"),
    ],
)
def test_where_is_something(said, thing):
    heard = parse(said)
    assert (heard.action, heard.item) == (Action.WHERE, thing)


@pytest.mark.parametrize("said", ["where are you", "where are you going"])
def test_where_about_the_robot_is_status(said):
    assert parse(said).action == Action.STATUS


@pytest.mark.parametrize(
    ("said", "when", "order"),
    [
        ("patrol every evening at eight", "daily 20:00", "patrol"),
        ("every morning at 7:30 patrol", "daily 07:30", "patrol"),
        ("go to area A in two minutes", "in 120", "go to area a"),
        ("in one hour, go charge", "in 3600", "go charge"),
        ("return home at 6 p.m.", "at 18:00", "return home"),
        ("go to area B at 14:15", "at 14:15", "go to area b"),
        ("patrol daily at eight", "", "patrol"),
        ("patrol at 9 at night", "at 21:00", "patrol"),
    ],
)
def test_scheduled_orders(said, when, order):
    heard = parse(said, ["area A", "area B"])
    assert (heard.action, heard.item, heard.place) == (Action.SCHEDULE, when, order)


@pytest.mark.parametrize(
    ("said", "what"), [("what's scheduled", "list"), ("clear the schedule", "clear")]
)
def test_asking_about_the_schedule(said, what):
    heard = parse(said)
    assert (heard.action, heard.item) == (Action.SCHEDULE, what)


@pytest.mark.parametrize(
    "said",
    [
        "do not patrol every evening at eight",
        "where are you in two minutes",
        "dance in two minutes",
    ],
)
def test_what_is_not_scheduled(said):
    assert parse(said).action != Action.SCHEDULE


def test_stop_wins_over_a_time():
    assert parse("stop in two minutes").action == Action.STOP


@pytest.mark.parametrize("text", ["Go to Area, eh?", "Go to area, A.", "drive to area, ay"])
def test_an_area_torn_from_its_letter(text: str) -> None:
    intent = parse(text, vocabulary=SIGN_NAMES)
    assert (intent.action, intent.place) == (Action.GO_TO, "area A")


@pytest.mark.parametrize(
    "text", ["go to the area, see you later", "go to area, eh, whatever", "nice area, eh?"]
)
def test_an_area_without_a_letter_is_no_destination(text: str) -> None:
    assert parse(text, vocabulary=SIGN_NAMES).action is Action.UNKNOWN


def test_a_letter_already_heard_is_kept() -> None:
    assert parse("Go to area B, eh?", vocabulary=SIGN_NAMES).place == "area B"


@pytest.mark.parametrize(
    ("text", "place"),
    [
        ("Go to the south. 8.", "south gate"),
        ("Send a robot to the south. Eight.", "south gate"),
        ("Send a robot to the north, eight.", "north gate"),
        ("Go to the north eight.", "north gate"),
        ("Go to the south. Gate.", "south gate"),
        ("Go to the East Inn.", "east end"),
        ("Go to the pick-up", "pick-up table"),
        ("Go to area age.", "area H"),
        ("Go to Area AF.", "area F"),
    ],
)
def test_names_as_they_are_misheard(text: str, place: str) -> None:
    known = ("south gate", "south corner", "north gate", "east end", "pick-up table")
    intent = parse(text, known, vocabulary=SIGN_NAMES)
    assert (intent.action, intent.place) == (Action.GO_TO, place)


@pytest.mark.parametrize(
    "text",
    [
        "Go to the south. 8.",  # no gate is known
        "Go to the south.",  # gate or corner
        "Go to the south, there are 8 of them",
        "Go to area.",
    ],
)
def test_a_misheard_name_needs_the_place_to_be_known(text: str) -> None:
    known = ("south gate", "south corner") if "8." not in text else ("south corner", "south side")
    assert parse(text, known, vocabulary=SIGN_NAMES).action is Action.UNKNOWN


def test_a_new_name_is_not_bent_to_a_known_one() -> None:
    intent = parse("remember this spot as the east inn", ("east end",))
    assert (intent.action, intent.place) == (Action.REMEMBER, "east inn")


@pytest.mark.parametrize(
    ("text", "action", "place"),
    [
        ("Send the robot to Area B.", Action.GO_TO, "area B"),
        ("Please send a rover to area C", Action.GO_TO, "area C"),
        ("Sent a Robot two Area G.", Action.GO_TO, "area G"),
        ("send the robot home", Action.RETURN_HOME, ""),
        ("don't send the robot to area B", Action.STOP, ""),
        ("we should send a robot to area B some day", Action.UNKNOWN, ""),
        ("they sent a robot to the moon", Action.UNKNOWN, ""),
    ],
)
def test_sending_the_robot(text: str, action: Action, place: str) -> None:
    intent = parse(text, vocabulary=SIGN_NAMES)
    assert (intent.action, intent.place) == (action, place)


def test_a_trip_in_the_best_order_is_marked():
    said = "visit area A, area C and area B in the best order"
    intent = parse(said, KNOWN)
    assert intent.action is Action.GO_TO
    assert intent.stops == ("area A", "area C", "area B")
    assert intent.item == "best"
    assert parse("go to area A and area B", KNOWN).item == ""
    assert parse("go to area A the shortest way", KNOWN).item == ""  # one stop, nothing to order


@pytest.mark.parametrize(
    "said, place",
    [("sweep area B", "area B"), ("Rover, please clean area A.", "area A")],
)
def test_sweeping(said, place):
    intent = parse(said, vocabulary=SIGN_NAMES)
    assert (intent.action, intent.place) == (Action.SWEEP, place)


def test_talk_of_cleaning_is_no_order():
    assert parse("clean up your act", vocabulary=SIGN_NAMES).action is Action.UNKNOWN
