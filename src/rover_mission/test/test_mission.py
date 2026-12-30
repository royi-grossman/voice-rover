"""The state machine: every command in every state, then the event sequences."""

import math

import pytest

from rover_mission import following, mission
from rover_mission.mission import (
    Action,
    Advice,
    Cancel,
    Dock,
    Explore,
    Mission,
    Navigate,
    Outcome,
    Place,
    SaveHere,
    Say,
    State,
    Undock,
)

DOCK = Place("charging station", -1.0, 0.2, 1.57)
HOME = Place("home", 0.0, 0.0, 0.0, source=2)
AREA_A = Place("area A", 3.0, 1.0, 1.5)
AREA_C = Place("area C", -2.0, 1.0, 0.0)


def said(effects):
    return " ".join(e.text for e in effects if isinstance(e, Say))


def goal(effects):
    return next((e for e in effects if isinstance(e, Navigate | Explore | Dock | Undock)), None)


def fresh():
    m = Mission()
    m.on_places([HOME, AREA_A])
    return m


def idle():
    return fresh()


def navigating():
    m = fresh()
    m.on_command(Action.GO_TO, "area A")
    return m


def searching():
    m = fresh()
    m.on_command(Action.GO_TO, "area B")
    return m


def exploring():
    m = fresh()
    m.on_command(Action.EXPLORE)
    return m


def paused():
    m = navigating()
    m.on_command(Action.PAUSE)
    return m


def succeeded():
    m = fresh()
    token = goal(m.on_command(Action.GO_TO, "area A")).token
    m.on_navigate_done(token, Outcome.SUCCEEDED)
    return m


def failed():
    m = fresh()
    token = goal(m.on_command(Action.GO_TO, "area A")).token
    token = goal(m.on_navigate_done(token, Outcome.FAILED)).token
    m.on_navigate_done(token, Outcome.FAILED)
    return m


def docking():
    m = fresh()
    m.on_dock(DOCK)
    m.on_battery(0.5, charging=False)
    m.on_command(Action.CHARGE)
    return m


def charging():
    m = docking()
    m.on_battery(0.5, charging=True)
    m.on_dock_done(m._token, Outcome.SUCCEEDED)
    return m


def undocking():
    m = charging()
    m.on_command(Action.GO_TO, "area A")
    return m


SETUPS = [
    idle, navigating, searching, exploring, paused, succeeded, failed, docking, charging, undocking
]  # fmt: skip
BEFORE = {
    idle: State.IDLE,
    navigating: State.NAVIGATING,
    searching: State.EXPLORING,
    exploring: State.EXPLORING,
    paused: State.PAUSED,
    succeeded: State.SUCCEEDED,
    failed: State.FAILED,
    docking: State.DOCKING,
    charging: State.CHARGING,
    undocking: State.UNDOCKING,
}
ON_CHARGER = (charging, undocking)
# command -> state afterwards; None means the command leaves the state alone.
COMMANDS = {
    "go to known": ((Action.GO_TO, "area A"), State.NAVIGATING),
    "go to unseen": ((Action.GO_TO, "area D"), State.EXPLORING),
    "go nowhere": ((Action.GO_TO, ""), None),
    "return home": ((Action.RETURN_HOME, ""), State.NAVIGATING),
    "explore": ((Action.EXPLORE, ""), State.EXPLORING),
    "charge": ((Action.CHARGE, ""), State.EXPLORING),
    "stop": ((Action.STOP, ""), State.IDLE),
    "remember": ((Action.REMEMBER, "kitchen"), None),
    "status": ((Action.STATUS, ""), None),
    "list": ((Action.LIST_PLACES, ""), None),
    "unknown": ((Action.UNKNOWN, ""), None),
    "patrol without areas": ((Action.PATROL, ""), None),
    "patrol one place": ((Action.PATROL, "area A"), None),
}


@pytest.mark.parametrize("command", COMMANDS)
@pytest.mark.parametrize("setup", SETUPS)
def test_command_in_state(setup, command):
    m = setup()
    assert m.state == BEFORE[setup]
    (action, place), expected = COMMANDS[command]
    effects = m.on_command(action, place)
    if action == Action.CHARGE and setup in (docking, *ON_CHARGER):
        expected = State.CHARGING if setup is charging else State.DOCKING
    elif setup in ON_CHARGER and expected not in (None, State.IDLE):
        expected = State.UNDOCKING  # whatever comes next, off the charger comes first
    assert m.state == (BEFORE[setup] if expected is None else expected)
    # The robot always answers: speech, or a request whose answer will be spoken.
    assert said(effects) or any(isinstance(e, SaveHere) for e in effects)


@pytest.mark.parametrize("setup", SETUPS)
@pytest.mark.parametrize("action", [Action.PAUSE, Action.RESUME])
def test_pause_and_resume_in_every_state(setup, action):
    m = setup()
    before = m.state
    effects = m.on_command(action)
    active = before in (State.NAVIGATING, State.EXPLORING, State.DOCKING, State.UNDOCKING)
    if action == Action.PAUSE and active:
        assert m.state == State.PAUSED and Cancel() in effects
    elif action == Action.RESUME and before == State.PAUSED:
        assert m.state == State.NAVIGATING and goal(effects).place == AREA_A
    else:
        assert m.state == before and goal(effects) is None
    assert said(effects)


@pytest.mark.parametrize("setup", SETUPS)
def test_stop_cancels_first_and_ignores_confidence(setup):
    effects = setup().on_command(Action.STOP, confidence=0.1)
    assert effects[0] == Cancel(everything=True)
    assert said(effects) == "Stopping."


@pytest.mark.parametrize("setup", SETUPS)
def test_low_confidence_asks_again(setup):
    m = setup()
    effects = m.on_command(Action.GO_TO, "area A", confidence=0.4)
    assert m.state == BEFORE[setup]
    assert "again" in said(effects) and goal(effects) is None


def test_new_destination_preempts_and_old_results_are_ignored():
    m = fresh()
    old = goal(m.on_command(Action.GO_TO, "area A")).token
    effects = m.on_command(Action.RETURN_HOME)
    assert effects[0] == Cancel() and goal(effects).place == HOME
    assert m.on_navigate_done(old, Outcome.SUCCEEDED) == []
    assert m.state == State.NAVIGATING


def test_result_after_stop_is_ignored():
    m = fresh()
    token = goal(m.on_command(Action.GO_TO, "area A")).token
    m.on_command(Action.STOP)
    assert m.on_navigate_done(token, Outcome.FAILED) == []
    assert m.state == State.IDLE


def test_navigation_failure_retries_once_then_says_so():
    m = fresh()
    token = goal(m.on_command(Action.GO_TO, "area A")).token
    retry = m.on_navigate_done(token, Outcome.FAILED)
    assert "again" in said(retry)
    last = m.on_navigate_done(goal(retry).token, Outcome.FAILED)
    assert m.state == State.FAILED and goal(last) is None and "can't get to area A" in said(last)


def test_cancel_from_elsewhere_is_not_fought():
    m = fresh()
    token = goal(m.on_command(Action.GO_TO, "area A")).token
    assert m.on_navigate_done(token, Outcome.CANCELED) == []
    assert m.state == State.IDLE


def test_unseen_place_is_explored_for_then_visited():
    m = fresh()
    token = goal(m.on_command(Action.GO_TO, "area C")).token
    assert m.on_explore_done(token, Outcome.SUCCEEDED, complete=False) == []
    effects = m.on_places([HOME, AREA_A, AREA_C])
    assert effects[0] == Cancel() and goal(effects).place == AREA_C
    assert "Found area C" in said(effects)
    assert m.on_explore_done(token, Outcome.CANCELED) == []
    assert m.state == State.NAVIGATING


def test_unseen_place_never_found():
    m = fresh()
    token = goal(m.on_command(Action.GO_TO, "area C")).token
    effects = m.on_explore_done(token, Outcome.SUCCEEDED, complete=True)
    assert m.state == State.FAILED and "didn't find area C" in said(effects)


def test_exploration_failure_retries_once():
    m = fresh()
    token = goal(m.on_command(Action.EXPLORE)).token
    retry = goal(m.on_explore_done(token, Outcome.FAILED))
    assert isinstance(retry, Explore)
    effects = m.on_explore_done(retry.token, Outcome.FAILED)
    assert m.state == State.FAILED and said(effects)


def test_exploring_finishes_and_announces_discoveries_once():
    m = fresh()
    token = goal(m.on_command(Action.EXPLORE)).token
    assert said(m.on_places([HOME, AREA_A, AREA_C])) == "I found area C."
    assert said(m.on_places([HOME, AREA_A, AREA_C])) == ""
    assert "finished" in said(m.on_explore_done(token, Outcome.SUCCEEDED, complete=True))
    assert m.state == State.SUCCEEDED


def test_pause_resume_of_a_search_keeps_the_target():
    m = searching()
    m.on_command(Action.PAUSE)
    effects = m.on_command(Action.RESUME)
    assert goal(effects).until_place == "area B"


def test_target_found_while_paused_is_driven_to_on_resume():
    m = searching()
    m.on_command(Action.PAUSE)
    assert goal(m.on_places([HOME, Place("area B", 1.0, 1.0, 0.0)])) is None
    assert goal(m.on_command(Action.RESUME)).place.name == "area B"


def test_corrected_place_resends_the_goal():
    m = navigating()
    assert goal(m.on_places([HOME, Place("area A", 3.05, 1.0, 1.5)])) is None
    moved = Place("area A", 3.6, 1.0, 1.5)
    assert goal(m.on_places([HOME, moved])).place == moved


def test_names_match_regardless_of_case():
    assert goal(fresh().on_command(Action.GO_TO, "Area a")).place == AREA_A


def test_wording_of_lists_status_and_saving():
    m = Mission()
    assert "don't know any places" in said(m.on_command(Action.LIST_PLACES))
    assert "where I started" in said(m.on_command(Action.RETURN_HOME))
    m.on_places([HOME, AREA_C, AREA_A])
    assert said(m.on_command(Action.LIST_PLACES)) == "I know area A and area C."
    token = goal(m.on_command(Action.GO_TO, "area A")).token
    m.on_distance(token, 4.2)
    assert said(m.on_command(Action.STATUS)) == "I'm on my way to area A, about 5 metres to go."
    assert m.on_command(Action.REMEMBER, "kitchen") == [SaveHere("kitchen")]
    assert said(m.on_saved("kitchen", True)) == "Got it. This is kitchen."


def test_does_not_explore_for_a_name_no_sign_can_say():
    mission = Mission(signs=["area A"])
    assert mission.on_command(Action.GO_TO, "coffee corner") == [
        Say("I don't know a place called coffee corner.")
    ]
    assert mission.state == State.IDLE
    assert any(isinstance(e, Explore) for e in mission.on_command(Action.GO_TO, "area a"))


@pytest.mark.parametrize(
    ("place", "answer"),
    [
        ("cafeteria", "I don't know a place called cafeteria."),
        ("area B or area D", "Did you say area B or area D?"),
    ],
)
def test_unknown_with_a_place_says_what_was_wrong_and_does_not_move(place, answer):
    m = navigating()
    assert m.on_command(Action.UNKNOWN, place, confidence=0.6) == [Say(answer)]
    assert m.state == State.NAVIGATING


# -- the arm ------------------------------------------------------------------------------------


def with_arm(holding=""):
    m = Mission(signs=["area A", "area B", mission.PICKUP])
    m.on_places([Place(mission.PICKUP, 1, 1, 0.0), Place("area B", 5, 5, 0.0)])
    m.on_arm(holding)
    return m


def only(effects, kind):
    (effect,) = [e for e in effects if isinstance(e, kind)]
    return effect


def bring_one(m, go, item):
    """From setting off to the table until the box stands in the area. Returns what comes then."""
    assert go.place.name == mission.PICKUP
    pick = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    assert (pick.pick, pick.item) == (True, "")
    m.on_arm(item)
    go = only(m.on_handle_done(pick.token, Outcome.SUCCEEDED, holds=item), Navigate)
    put = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    assert (put.pick, put.item, put.place.name) == (False, item, "area B")
    m.on_arm("")
    return m.on_handle_done(put.token, Outcome.SUCCEEDED)


def test_all_the_boxes_until_the_table_stays_empty():
    m = with_arm()
    go = only(m.on_command(Action.DELIVER, "area B", item="all"), Navigate)
    for item in ("red box", "blue box", "red box"):
        effects = bring_one(m, go, item)
        assert effects[0] == Say(f"The {item} is at area B.")
        go = only(effects, Navigate)
    pick = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    done = m.on_handle_done(pick.token, Outcome.FAILED, "empty", mission.Advice.EMPTY)
    assert done == [Say("The table is empty. I took 3 boxes to area B.")]
    assert m.state == State.SUCCEEDED


def test_charging_in_the_middle_of_all_the_boxes_does_not_change_their_number():
    m = with_arm()
    m.on_dock(PLATE)
    go = only(m.on_command(Action.DELIVER, "area B", item="all"), Navigate)
    for item in ("red box", "blue box"):
        go = only(bring_one(m, go, item), Navigate)
    dock = only(m.on_battery(0.15, False), mission.Dock)
    m.on_dock_done(dock.token, Outcome.SUCCEEDED)
    m.on_battery(0.5, True)
    m.on_battery(1.0, True)
    leave = only(m.on_command(Action.RESUME), mission.Undock)
    go = only(m.on_undock_done(leave.token, Outcome.SUCCEEDED), Navigate)
    go = only(bring_one(m, go, "red box"), Navigate)
    pick = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    done = m.on_handle_done(pick.token, Outcome.FAILED, "empty", mission.Advice.EMPTY)
    assert done == [Say("The table is empty. I took 3 boxes to area B.")]
    m.on_command(Action.DELIVER, "area B", item="all")  # the next order counts from the start
    assert m._brought == 0


def test_stop_ends_bringing_all_the_boxes():
    m = with_arm()
    go = only(m.on_command(Action.DELIVER, "area B", item="all"), Navigate)
    go = only(bring_one(m, go, "red box"), Navigate)
    m.on_command(Action.STOP)
    assert m.state == State.IDLE
    assert m.on_navigate_done(go.token, Outcome.SUCCEEDED) == []
    # The next order is for one box again.
    pick = only(
        m.on_navigate_done(
            only(m.on_command(Action.DELIVER, "area B", item="red box"), Navigate).token,
            Outcome.SUCCEEDED,
        ),
        mission.Handle,
    )
    m.on_arm("red box")
    go = only(m.on_handle_done(pick.token, Outcome.SUCCEEDED), Navigate)
    put = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    m.on_handle_done(put.token, Outcome.SUCCEEDED)
    assert m.state == State.SUCCEEDED


def test_all_the_boxes_begin_with_the_one_in_the_hand_and_end_when_the_area_is_full():
    m = with_arm("blue box")
    go = only(m.on_command(Action.DELIVER, "area B", item="all"), Navigate)
    assert go.place.name == "area B"
    put = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    full = "the area is full. I keep the blue box for now"
    assert m.on_handle_done(put.token, Outcome.FAILED, full) == [Say(f"Sorry, {full}.")]
    assert m.state == State.FAILED


def test_all_the_boxes_go_on_after_a_pause_and_need_a_place():
    m = with_arm()
    assert m.on_command(Action.DELIVER, item="all") == [Say("Where should I take the boxes?")]
    go = only(m.on_command(Action.DELIVER, "area B", item="all"), Navigate)
    pick = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    m.on_command(Action.PAUSE)
    again = only(m.on_command(Action.RESUME), mission.Handle)
    assert again.token != pick.token and again.item == ""
    go = only(m.on_handle_done(again.token, Outcome.SUCCEEDED, holds="red box"), Navigate)
    assert go.place.name == "area B"


def test_what_the_arm_has_to_say_after_a_box():
    m = with_arm("red box")
    go = only(m.on_command(Action.DELIVER, "area B", item="red box"), Navigate)
    put = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    left = "I leave out 4 places there, my arm doesn't reach them"
    done = m.on_handle_done(put.token, Outcome.SUCCEEDED, left)
    assert done == [Say("The red box is at area B."), Say(f"{left}.")]


def test_a_delivery_from_the_table_to_the_floor():
    m = with_arm()
    go = only(m.on_command(Action.DELIVER, "area B", item="red box"), Navigate)
    assert go.place.name == mission.PICKUP
    pick = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    assert (pick.pick, pick.item, m.state) == (True, "red box", State.HANDLING)
    m.on_arm("red box")
    go = only(m.on_handle_done(pick.token, Outcome.SUCCEEDED), Navigate)
    assert go.place.name == "area B"
    put = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    assert (put.pick, put.place.name) == (False, "area B")
    m.on_arm("")
    assert m.on_handle_done(put.token, Outcome.SUCCEEDED) == [Say("The red box is at area B.")]
    assert m.state == State.SUCCEEDED


def at_the_table(x=0.0, y=1.0):
    """With the arm, at (x, y); the table's sign is at (0, 2) and looks towards the start."""
    m = with_arm()
    m.on_places([Place(mission.PICKUP, 0.0, 1.2, math.pi / 2, sign=0.8), AREA_A])
    m.on_people([], following.Robot(x, y, 0.0), 1.0)
    return m


def test_a_robot_in_front_of_the_table_does_not_drive_there_first():
    m = at_the_table(y=0.7)
    effects = m.on_command(Action.DELIVER, "area A", item="red box")
    assert said(effects) == "Getting the red box." and goal(effects) is None
    pick = only(effects, mission.Handle)
    assert pick.pick and pick.place.name == mission.PICKUP
    # The arm sees no table: once there, whatever the reason, it is not sent away again.
    go = only(
        m.on_handle_done(pick.token, Outcome.FAILED, "why", mission.Advice.GO_THERE), Navigate
    )
    assert go.place.name == mission.PICKUP
    pick = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    assert said(m.on_handle_done(pick.token, Outcome.FAILED, "why", mission.Advice.GO_THERE)) == (
        "Sorry, why."
    )
    assert m.state == State.FAILED


@pytest.mark.parametrize("x, y", [(0.0, -1.0), (0.0, 3.0), (2.5, 1.9)])  # far away, behind, beside
def test_from_elsewhere_it_drives_to_the_table(x, y):
    effects = at_the_table(x, y).on_command(Action.DELIVER, "area A", item="red box")
    assert goal(effects).place.name == mission.PICKUP


def test_one_sentence_when_the_box_is_lifted():
    for place, words in (
        ("area A", "I have the red box and take it to area A."),
        ("area B", "I have the red box and look for area B now."),
    ):
        m = at_the_table()
        pick = only(m.on_command(Action.DELIVER, place, item="red box"), mission.Handle)
        effects = m.on_handle_done(pick.token, Outcome.SUCCEEDED)
        assert [e.text for e in effects if isinstance(e, Say)] == [words]


def test_a_failed_grasp_ends_the_delivery():
    m = with_arm()
    go = only(m.on_command(Action.DELIVER, "area B", item="red box"), Navigate)
    pick = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    said = m.on_handle_done(pick.token, Outcome.FAILED, "I don't see the red box here")
    assert said == [Say("Sorry, I don't see the red box here.")]
    assert m.state == State.FAILED


def test_stop_while_gripping_forgets_the_delivery():
    m = with_arm()
    go = only(m.on_command(Action.DELIVER, "area B", item="red box"), Navigate)
    pick = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    assert Cancel(everything=True) in m.on_command(Action.STOP)
    assert m.on_handle_done(pick.token, Outcome.SUCCEEDED) == []
    assert m.state == State.IDLE
    # The next journey is only a journey.
    go = only(m.on_command(Action.GO_TO, "area B"), Navigate)
    assert m.on_navigate_done(go.token, Outcome.SUCCEEDED) == [Say("I've arrived at area B.")]


def test_pause_and_resume_while_gripping():
    m = with_arm()
    go = only(m.on_command(Action.DELIVER, "area B", item="red box"), Navigate)
    m.on_navigate_done(go.token, Outcome.SUCCEEDED)
    assert Cancel() in m.on_command(Action.PAUSE)
    again = only(m.on_command(Action.RESUME), mission.Handle)
    assert (again.pick, again.item, m.state) == (True, "red box", State.HANDLING)


def test_a_held_box_goes_straight_to_its_place_or_down():
    m = with_arm("blue box")
    assert only(m.on_command(Action.DELIVER, "area B", item="blue box"), Navigate).place.name == (
        "area B"
    )
    down = only(m.on_command(Action.DELIVER), mission.Handle)
    assert (down.pick, down.place) == (False, None)
    m = with_arm("blue box")
    (said,) = m.on_command(Action.DELIVER, "area B", item="red box")
    assert "still holding the blue box" in said.text


def test_without_an_arm_or_a_box():
    m = Mission()
    assert m.on_command(Action.DELIVER, "area B", item="red box") == [
        Say("I don't have an arm for that.")
    ]
    assert with_arm().on_command(Action.DELIVER) == [Say("I'm not holding anything.")]


def test_near_the_table_the_arm_takes_over():
    m = with_arm()
    go = only(m.on_command(Action.DELIVER, "area B", item="red box"), Navigate)
    assert m.on_distance(go.token, 0.0) == []  # Nav2 before its first plan
    assert m.on_distance(go.token, 3.0) == []
    cancel, pick = m.on_distance(go.token, 0.4)
    assert (cancel, pick.pick, m.state) == (Cancel(), True, State.HANDLING)
    assert m.on_navigate_done(go.token, Outcome.CANCELED) == []
    go = only(m.on_command(Action.GO_TO, "area B"), Navigate)  # without a box: all the way
    m.on_distance(go.token, 3.0)
    assert m.on_distance(go.token, 0.4) == []


# -- tours and patrols ----------------------------------------------------------------------------

AREA_B = Place("area B", 1.0, 4.0, 0.0)
AREA_D = Place("area D", 6.0, 4.0, 0.0)
EVERYWHERE = [HOME, AREA_A, AREA_B, AREA_C, AREA_D]


def touring(*stops, action=Action.GO_TO, places=EVERYWHERE):
    m = Mission(signs=["area A", "area B", "area C", "area D"])
    m.on_places(places)
    return m, m.on_command(action, stops[0] if stops else "", stops=stops)


def arrive(m, effects):
    return m.on_navigate_done(goal(effects).token, Outcome.SUCCEEDED)


def block(m, effects):
    retry = m.on_navigate_done(goal(effects).token, Outcome.FAILED)
    return m.on_navigate_done(goal(retry).token, Outcome.FAILED)


def test_tour_visits_the_places_in_order_and_says_what_comes_next():
    m, effects = touring("area C", "area A", "home")
    assert said(effects) == "Okay, area C, then area A, then home. Heading to area C."
    assert goal(effects).place == AREA_C and m.remaining == ("area A", "home")
    effects = arrive(m, effects)
    assert said(effects) == "I've arrived at area C. Heading to area A."
    assert goal(effects).place == AREA_A and m.remaining == ("home",)
    effects = arrive(m, effects)
    assert said(effects) == "I've arrived at area A. Heading home."
    assert m.state == State.NAVIGATING and m.remaining == ()
    effects = arrive(m, effects)
    assert said(effects) == "I'm back where I started." and goal(effects) is None
    assert (m.state, m.detail) == (State.SUCCEEDED, "arrived")


def test_tour_explores_for_an_unseen_place_and_goes_on():
    m, effects = touring("area A", "area C", "area B", places=[HOME, AREA_A, AREA_B])
    effects = arrive(m, effects)
    assert goal(effects).until_place == "area C" and "haven't seen area C" in said(effects)
    effects = m.on_places(EVERYWHERE)
    assert goal(effects).place == AREA_C and m.remaining == ("area B",)
    assert goal(arrive(m, effects)).place == AREA_B


@pytest.mark.parametrize("setup", [idle, navigating, paused])
def test_unknown_name_in_a_tour_changes_nothing(setup):
    m = setup()
    m._signs = {"area a", "area b"}
    before = (m.state, m.place, m.remaining)
    effects = m.on_command(Action.GO_TO, "area A", stops=["area A", "kitchen", "area B"])
    assert effects == [Say("I don't know a place called kitchen.")]
    assert (m.state, m.place, m.remaining) == before


def test_unknown_command_during_a_tour_leaves_it_running():
    m, _ = touring("area A", "area C")
    assert goal(m.on_command(Action.UNKNOWN, "kitchen")) is None
    assert (m.state, m.place, m.remaining) == (State.NAVIGATING, "area A", ("area C",))


def test_unreachable_stop_is_skipped_and_reported():
    m, effects = touring("area A", "area B", "area C")
    effects = block(m, arrive(m, effects))
    assert "can't get to area B" in said(effects) and "skipping area B" in said(effects)
    assert goal(effects).place == AREA_C
    # The next stop has its own retry.
    retry = m.on_navigate_done(goal(effects).token, Outcome.FAILED)
    assert goal(retry).place == AREA_C
    arrive(m, retry)
    assert (m.state, m.detail) == (State.SUCCEEDED, "arrived, skipped area B")


def test_unreachable_last_stop_fails_the_mission():
    m, effects = touring("area A", "area B")
    effects = block(m, arrive(m, effects))
    assert m.state == State.FAILED and goal(effects) is None
    assert "can't get to area B" in said(effects)


def test_place_that_is_never_found_is_skipped():
    m, effects = touring("area B", "area A", places=[HOME, AREA_A])
    effects = m.on_explore_done(goal(effects).token, Outcome.SUCCEEDED, complete=True)
    assert "didn't find area B" in said(effects) and goal(effects).place == AREA_A


@pytest.mark.parametrize("action", [Action.GO_TO, Action.PATROL])
def test_stop_clears_the_stops(action):
    m, effects = touring("area A", "area B", "area C", action=action)
    token = goal(effects).token
    assert m.on_command(Action.STOP)[0] == Cancel(everything=True)
    assert (m.state, m.remaining) == (State.IDLE, ())
    # Neither the old goal, a discovery nor "carry on" sets the robot moving again.
    for outcome in Outcome:
        assert m.on_navigate_done(token, outcome) == []
    assert goal(m.on_places(EVERYWHERE)) is None
    assert goal(m.on_command(Action.RESUME)) is None
    assert m.state == State.IDLE
    # A later trip ends where it should.
    arrive(m, m.on_command(Action.GO_TO, "area D"))
    assert m.state == State.SUCCEEDED


@pytest.mark.parametrize("action", [Action.GO_TO, Action.PATROL])
def test_pause_and_carry_on_keep_the_stops(action):
    m, effects = touring("area A", "area B", "area C", action=action)
    effects = arrive(m, effects)
    old, ahead = goal(effects).token, m.remaining
    assert ahead[0] == "area C"
    m.on_command(Action.PAUSE)
    assert m.state == State.PAUSED and m.remaining == ahead
    assert m.on_navigate_done(old, Outcome.SUCCEEDED) == []
    assert "After that, area C" in said(m.on_command(Action.STATUS))
    effects = m.on_command(Action.RESUME)
    assert goal(effects).place == AREA_B and m.remaining == ahead
    assert goal(arrive(m, effects)).place == AREA_C


@pytest.mark.parametrize("action", [Action.GO_TO, Action.PATROL])
@pytest.mark.parametrize(
    "command", [(Action.GO_TO, "area D"), (Action.RETURN_HOME,), (Action.EXPLORE,)]
)
def test_a_new_command_replaces_the_stops(action, command):
    m, _ = touring("area A", "area B", "area C", action=action)
    effects = m.on_command(*command)
    assert effects[0] == Cancel() and m.remaining == ()
    if command[0] is not Action.EXPLORE:
        assert goal(arrive(m, effects)) is None and m.state == State.SUCCEEDED


def test_a_tour_replaces_a_tour():
    m, _ = touring("area A", "area B", "area C")
    effects = m.on_command(Action.GO_TO, "area D", stops=["area D", "area A"])
    assert effects[0] == Cancel() and goal(effects).place == AREA_D and m.remaining == ("area A",)


def test_cancel_from_elsewhere_ends_the_tour():
    m, effects = touring("area A", "area B")
    assert m.on_navigate_done(goal(effects).token, Outcome.CANCELED) == []
    assert (m.state, m.remaining) == (State.IDLE, ())


def test_patrol_goes_round_until_told_to_stop():
    m, effects = touring("area A", "area B", "area D", action=Action.PATROL)
    assert "Patrolling area A, area B and area D." in said(effects)
    visited = []
    for _ in range(7):
        visited.append(goal(effects).place.name[-1])
        assert len(m.remaining) == 2 and m.detail.startswith("on patrol")
        effects = arrive(m, effects)
    assert "".join(visited) == "ABDABDA"
    m.on_command(Action.STOP)
    assert (m.state, m.remaining) == (State.IDLE, ())


def test_patrol_without_places_takes_every_known_area():
    m, effects = touring(action=Action.PATROL, places=[HOME, AREA_D, AREA_A, AREA_C])
    assert goal(effects).place == AREA_A and m.remaining == ("area C", "area D")


def test_patrol_needs_two_places():
    m, effects = touring(action=Action.PATROL, places=[HOME, AREA_A])
    assert "explore first" in said(effects) and goal(effects) is None
    for stops in (["area A"], ["area A", "Area A"]):
        effects = m.on_command(Action.PATROL, "area A", stops=stops)
        assert "at least two" in said(effects) and goal(effects) is None
    assert m.state == State.IDLE


def test_patrol_tries_a_blocked_stop_again_next_round():
    m, effects = touring("area A", "area B", "area D", action=Action.PATROL)
    effects = block(m, arrive(m, effects))
    assert goal(effects).place == AREA_D and m.remaining == ("area A", "area B")
    effects = arrive(m, arrive(m, effects))
    assert goal(effects).place == AREA_B
    assert goal(arrive(m, effects)).place == AREA_D


def test_patrol_ends_when_fewer_than_two_stops_can_be_reached():
    m, effects = touring("area A", "area B", "area D", action=Action.PATROL)
    effects = block(m, block(m, arrive(m, effects)))
    assert m.state == State.FAILED and goal(effects) is None and m.remaining == ()
    assert "too few" in said(effects)


def test_patrol_drops_a_place_that_does_not_exist():
    places = [HOME, AREA_A, AREA_D]
    m, effects = touring("area B", "area A", "area D", action=Action.PATROL, places=places)
    effects = m.on_explore_done(goal(effects).token, Outcome.SUCCEEDED, complete=True)
    assert goal(effects).place == AREA_A and m.remaining == ("area D",)


# -- charging --------------------------------------------------------------------------------------


def test_go_charge_docks_at_the_known_station():
    m = navigating()
    m.on_dock(DOCK)
    effects = m.on_command(Action.CHARGE)
    assert effects[0] == Cancel() and goal(effects).pose == DOCK
    assert (m.state, m.place) == (State.DOCKING, "charging station")
    assert "charger" in said(m.on_dock_done(goal(effects).token, Outcome.SUCCEEDED))
    assert m.state == State.CHARGING


def test_go_charge_looks_for_an_unseen_station_first():
    m = fresh()
    search = goal(m.on_command(Action.CHARGE))
    # Not "until charging station": a place saved under that name must not end the search.
    assert search == Explore(search.token, "")
    effects = m.on_dock(DOCK)
    assert effects[0] == Cancel() and goal(effects).pose == DOCK
    assert m.state == State.DOCKING
    station = Place("charging station", -1.0, 0.5, 1.57)
    assert m.on_places([HOME, AREA_A, station]) == [], "found once, said once"


def test_go_charge_without_a_station_in_the_building():
    m = fresh()
    token = goal(m.on_command(Action.CHARGE)).token
    effects = m.on_explore_done(token, Outcome.SUCCEEDED, complete=True)
    assert m.state == State.FAILED and "charging station" in said(effects)
    unmarked = Mission(signs=["area A"])
    assert goal(unmarked.on_command(Action.CHARGE)) is None and unmarked.state == State.IDLE


def test_docking_failure_retries_once_then_says_so():
    m = docking()
    retry = m.on_dock_done(m._token, Outcome.FAILED)
    assert isinstance(goal(retry), Dock) and "again" in said(retry)
    last = m.on_dock_done(goal(retry).token, Outcome.FAILED)
    assert m.state == State.FAILED and goal(last) is None and "charger" in said(last)


def test_docking_result_after_stop_is_ignored():
    m = docking()
    token = m._token
    assert m.on_command(Action.STOP)[0] == Cancel(everything=True)
    assert m.on_dock_done(token, Outcome.FAILED) == []
    assert m.on_dock_done(token, Outcome.CANCELED) == []
    assert m.state == State.IDLE


def test_a_corrected_dock_sends_the_goal_again():
    m = docking()
    assert m.on_dock(Place("charging station", -1.05, 0.2, 1.57)) == []
    moved = Place("charging station", -1.5, 0.2, 1.57)
    effects = m.on_dock(moved)
    # The docking server takes no new goal while it works on one.
    assert effects[0] == Cancel() and goal(effects).pose == moved


def test_small_corrections_of_the_dock_add_up():
    m = docking()
    sent = []
    for step in range(1, 5):
        pose = Place("charging station", DOCK.x - 0.25 * step, DOCK.y, DOCK.yaw)
        sent += [e.pose.x for e in m.on_dock(pose) if isinstance(e, Dock)]
    assert sent == [DOCK.x - 0.5, DOCK.x - 1.0]


@pytest.mark.parametrize(
    ("command", "after"),
    [
        ((Action.GO_TO, "area A"), Navigate),
        ((Action.GO_TO, "area D"), Explore),
        ((Action.RETURN_HOME, ""), Navigate),
        ((Action.EXPLORE, ""), Explore),
    ],
)
@pytest.mark.parametrize("stopped", [False, True])
def test_leaving_the_charger_undocks_first(command, after, stopped):
    m = charging()
    if stopped:
        m.on_command(Action.STOP)
    effects = m.on_command(*command)
    assert isinstance(goal(effects), Undock) and m.state == State.UNDOCKING
    m.on_battery(0.5, charging=False)
    assert isinstance(goal(m.on_undock_done(goal(effects).token, Outcome.SUCCEEDED)), after)


def test_undocking_that_fails_off_the_charger_goes_on():
    m = undocking()
    m.on_battery(0.5, charging=False)
    assert goal(m.on_undock_done(m._token, Outcome.FAILED)).place == AREA_A


def test_undocking_that_fails_on_the_charger_retries_once():
    m = undocking()
    retry = goal(m.on_undock_done(m._token, Outcome.FAILED))
    assert isinstance(retry, Undock)
    effects = m.on_undock_done(retry.token, Outcome.FAILED)
    assert m.state == State.FAILED and "can't get off" in said(effects)


def test_pause_and_resume_while_docking_and_undocking():
    m = docking()
    m.on_command(Action.PAUSE)
    assert goal(m.on_command(Action.RESUME)).pose == DOCK
    m = undocking()
    m.on_command(Action.PAUSE)
    assert isinstance(goal(m.on_command(Action.RESUME)), Undock)


def test_going_to_the_station_while_on_the_charger_stays():
    m = charging()
    m.on_places([HOME, Place("charging station", -1.0, 0.5, 1.57)])
    effects = m.on_command(Action.GO_TO, "charging station")
    assert goal(effects) is None and m.state == State.CHARGING


def test_says_when_full_and_when_the_contact_is_lost():
    m = charging()
    assert m.on_battery(0.8, charging=True) == []
    assert "fully charged" in said(m.on_battery(1.0, charging=True))
    assert m.state == State.SUCCEEDED
    assert m.on_battery(1.0, charging=True) == []


def test_losing_the_charger_docks_again_once_then_says_so():
    m = charging()
    effects = m.on_battery(0.6, charging=False)
    assert "lost contact" in said(effects) and goal(effects).pose == DOCK
    dock_succeeds(m)
    effects = m.on_battery(0.6, charging=False)
    assert "keep losing contact" in said(effects) and goal(effects) is None
    assert m.state == State.FAILED
    assert m.on_battery(0.6, charging=False) == []


def test_go_charge_while_undocking_docks_again():
    m = undocking()
    effects = m.on_command(Action.CHARGE)
    # The plate still reports a current: it takes a moment until the robot has left it.
    assert effects[0] == Cancel() and goal(effects).pose == DOCK and m.state == State.DOCKING


def test_status_mentions_a_battery_that_is_measured():
    assert said(idle().on_command(Action.STATUS)) == "I'm waiting for you."
    assert said(charging().on_command(Action.STATUS)) == (
        "I'm charging. My battery is at 50 percent."
    )


# -- a low battery ---------------------------------------------------------------------------------


def dock_succeeds(m, level=0.2):
    m.on_battery(level, charging=True)
    m.on_dock_done(m._token, Outcome.SUCCEEDED)
    assert m.state == State.CHARGING


def drain(m, level=0.2):
    """The battery as it reports twice a second; returns what the robot does about it."""
    effects = m.on_battery(level + 0.01, charging=False)
    assert effects == []
    return m.on_battery(level, charging=False)


def dock_known(setup):
    m = setup()
    m.on_dock(DOCK)
    return m


@pytest.mark.parametrize("setup", [navigating, searching, exploring])
def test_low_battery_puts_the_task_off_and_goes_on_when_told(setup):
    m = dock_known(setup)
    task, state = m.place, m.state
    effects = drain(m)
    assert effects[0] == Cancel() and goal(effects).pose == DOCK
    assert "low, at 20 percent" in said(effects)
    assert m.on_battery(0.19, charging=False) == [], "says it once"
    m.on_battery(0.19, charging=True)
    m.on_dock_done(m._token, Outcome.SUCCEEDED)
    effects = m.on_battery(1.0, charging=True)
    assert m.state == State.PAUSED and "carry on" in said(effects) and goal(effects) is None
    assert isinstance(goal(m.on_command(Action.RESUME)), Undock)
    m.on_battery(1.0, charging=False)
    m.on_undock_done(m._token, Outcome.SUCCEEDED)
    assert (m.place, m.state) == (task, state)


@pytest.mark.parametrize("setup", [idle, succeeded, failed])
def test_low_battery_without_a_task_goes_to_charge(setup):
    m = dock_known(setup)
    assert goal(drain(m)).pose == DOCK
    m.on_battery(0.2, charging=True)
    m.on_dock_done(m._token, Outcome.SUCCEEDED)
    m.on_battery(1.0, charging=True)
    assert m.state == State.SUCCEEDED


def test_low_battery_with_an_unknown_station_only_warns_until_it_is_found():
    m = exploring()
    effects = drain(m)
    assert "don't know where" in said(effects) and goal(effects) is None
    assert m.state == State.EXPLORING
    assert m.on_battery(0.19, charging=False) == []
    m.on_dock(DOCK)
    assert goal(m.on_battery(0.19, charging=False)).pose == DOCK


def test_low_battery_while_paused_waits_for_the_person():
    m = dock_known(paused)
    effects = drain(m)
    assert goal(effects) is None and m.state == State.PAUSED and "low" in said(effects)
    assert m.on_battery(0.19, charging=False) == []
    assert isinstance(goal(m.on_command(Action.RESUME)), Dock)
    m.on_battery(0.19, charging=True)
    m.on_dock_done(m._token, Outcome.SUCCEEDED)
    # Halfway charged is good enough if the person says so.
    assert isinstance(goal(m.on_command(Action.RESUME)), Undock) and m.place == "area A"


def test_stop_wins_over_a_low_battery():
    m = dock_known(navigating)
    m.on_command(Action.STOP)
    effects = drain(m)
    assert goal(effects) is None and "low" in said(effects)
    assert m.on_battery(0.15, charging=False) == [] and m.state == State.IDLE
    # Stopped on the way to the charger.
    m = dock_known(navigating)
    assert goal(drain(m))
    m.on_command(Action.STOP)
    assert m.on_battery(0.15, charging=False) == [] and m.state == State.IDLE
    assert goal(m.on_command(Action.CHARGE)).pose == DOCK


def test_a_task_given_with_a_low_battery_is_finished_first():
    m = dock_known(navigating)
    drain(m)
    token = goal(m.on_command(Action.GO_TO, "area A")).token
    assert m.on_battery(0.15, charging=False) == [] and m.state == State.NAVIGATING
    m.on_navigate_done(token, Outcome.SUCCEEDED)
    assert goal(m.on_battery(0.14, charging=False)).pose == DOCK


def test_low_battery_on_the_way_to_charge_only_warns():
    m = docking()
    effects = drain(m)
    assert "low" in said(effects) and goal(effects) is None
    assert m.on_battery(0.19, charging=False) == [] and m.state == State.DOCKING


def test_a_docking_that_failed_is_not_tried_forever():
    m = dock_known(idle)
    token = goal(drain(m)).token
    token = goal(m.on_dock_done(token, Outcome.FAILED)).token
    m.on_dock_done(token, Outcome.FAILED)
    assert m.on_battery(0.15, charging=False) == [] and m.state == State.FAILED


@pytest.mark.parametrize("setup", [navigating, exploring])
def test_a_task_put_off_survives_losing_the_charger(setup):
    m = dock_known(setup)
    task, state = m.place, m.state
    drain(m)
    dock_succeeds(m)
    # A bad contact: every docking succeeds and is lost again.
    docks = 0
    for _ in range(10):
        effects = m.on_battery(0.2, charging=False)
        if goal(effects) is None:
            break
        docks += 1
        dock_succeeds(m)
    assert docks == 1 and m.state == State.FAILED and "carry on" in said(effects)
    assert m.on_battery(0.19, charging=False) == [], "and leaves it at that"
    m.on_command(Action.RESUME)
    assert (m.place, m.state) == (task, state)


def test_carrying_on_after_docking_has_failed():
    m = dock_known(navigating)
    drain(m)
    token = goal(m.on_dock_done(m._token, Outcome.FAILED)).token
    effects = m.on_dock_done(token, Outcome.FAILED)
    assert m.state == State.FAILED and "carry on and I'll go on to area A" in said(effects)
    assert goal(m.on_command(Action.RESUME)).place == AREA_A
    # The person knows about the battery, so this drive is finished before the next attempt.
    assert m.on_battery(0.15, charging=False) == [] and m.state == State.NAVIGATING


def test_a_battery_that_stops_reporting_is_unknown():
    m = dock_known(paused)
    assert m.on_battery_lost() == [], "it never reported"
    drain(m)
    assert "can't read my battery" in said(m.on_battery_lost())
    assert m.on_battery_lost() == [], "says it once"
    assert "percent" not in said(m.on_command(Action.STATUS))
    # Charging was due when it is told to go on, but only by the old value.
    assert goal(m.on_command(Action.RESUME)).place == AREA_A
    # Back, and still low: that is news again.
    assert goal(m.on_battery(0.18, charging=False)).pose == DOCK


def test_warns_again_after_charging():
    m = dock_known(idle)
    drain(m)
    m.on_battery(0.9, charging=True)
    m.on_dock_done(m._token, Outcome.SUCCEEDED)
    m.on_command(Action.STOP)
    m.on_command(Action.EXPLORE)
    m.on_battery(0.9, charging=False)
    m.on_undock_done(m._token, Outcome.SUCCEEDED)
    assert "low" in said(drain(m)) and m.state == State.DOCKING


# -- tours, patrols and the charger ----------------------------------------------------------------


def patrolling(level=0.5):
    """On the way from area A to area B, with area D after that and the charger known."""
    m, effects = touring("area A", "area B", "area D", action=Action.PATROL)
    m.on_dock(DOCK)
    m.on_battery(level, charging=False)
    return m, arrive(m, effects)


def charge_up(m):
    dock_succeeds(m)
    return m.on_battery(1.0, charging=True)


def test_a_patrol_goes_on_with_the_right_stop_after_charging():
    m, _ = patrolling()
    effects = m.on_battery(0.19, charging=False)
    assert effects[0] == Cancel() and isinstance(goal(effects), Dock)
    assert "then on with the patrol" in said(effects)
    assert (m.place, m.remaining) == ("charging station", ())
    effects = charge_up(m)
    assert isinstance(goal(effects), Undock) and "on with the patrol" in said(effects)
    effects = m.on_undock_done(goal(effects).token, Outcome.SUCCEEDED)
    assert goal(effects).place == AREA_B and m.remaining == ("area D", "area A")
    assert m.detail.startswith("on patrol")
    for expected in (AREA_D, AREA_A, AREA_B):
        effects = arrive(m, effects)
        assert goal(effects).place == expected


def test_a_patrol_ordered_on_a_low_battery_charges_between_two_stops():
    m = Mission()
    m.on_places(EVERYWHERE)
    m.on_dock(DOCK)
    m.on_battery(0.15, charging=False)
    m.on_command(Action.STOP)
    effects = m.on_command(Action.PATROL, stops=["area A", "area B", "area D"])
    assert goal(effects).place == AREA_A
    assert m.on_battery(0.14, charging=False) == [], "the person's order comes first"
    effects = arrive(m, effects)
    assert "arrived at area A" in said(effects) and isinstance(goal(effects), Dock)
    effects = charge_up(m)
    effects = m.on_undock_done(goal(effects).token, Outcome.SUCCEEDED)
    assert goal(effects).place == AREA_B and m.remaining == ("area D", "area A")


def test_a_tour_ordered_on_a_low_battery_is_finished_first():
    m = Mission()
    m.on_places(EVERYWHERE)
    m.on_dock(DOCK)
    m.on_battery(0.15, charging=False)
    effects = arrive(m, m.on_command(Action.GO_TO, stops=["area A", "area B"]))
    assert goal(effects).place == AREA_B
    arrive(m, effects)
    assert isinstance(goal(m.on_battery(0.14, charging=False)), Dock)


def test_a_blocked_stop_is_still_known_as_skipped_after_charging():
    m, effects = touring("area A", "area B", "area C")
    m.on_dock(DOCK)
    m.on_battery(0.5, charging=False)
    block(m, arrive(m, effects))
    m.on_battery(0.19, charging=False)
    assert "go on to area C" in said(charge_up(m))
    assert (m.state, m.place, m.remaining) == (State.PAUSED, "area C", ())
    effects = m.on_command(Action.RESUME)
    effects = m.on_undock_done(goal(effects).token, Outcome.SUCCEEDED)
    arrive(m, effects)
    assert (m.state, m.detail) == (State.SUCCEEDED, "arrived, skipped area B")


def test_a_tour_put_off_for_charging_keeps_its_stops_and_waits():
    m, effects = touring("area A", "area B", "area C", "area D")
    m.on_dock(DOCK)
    m.on_battery(0.5, charging=False)
    arrive(m, effects)
    m.on_battery(0.19, charging=False)
    assert goal(charge_up(m)) is None
    assert (m.state, m.place, m.remaining) == (State.PAUSED, "area B", ("area C", "area D"))
    effects = m.on_command(Action.RESUME)
    effects = m.on_undock_done(goal(effects).token, Outcome.SUCCEEDED)
    assert goal(effects).place == AREA_B
    assert goal(arrive(m, effects)).place == AREA_C


def test_setting_off_to_the_next_stop_leaves_the_charger_first():
    m, effects = touring("area A", "area B")
    m.on_battery(0.5, charging=True)  # somebody pushed it there
    effects = arrive(m, effects)
    assert isinstance(goal(effects), Undock) and "Heading to area B" in said(effects)
    effects = m.on_undock_done(goal(effects).token, Outcome.SUCCEEDED)
    assert goal(effects).place == AREA_B


@pytest.mark.parametrize("action", [Action.GO_TO, Action.PATROL])
def test_a_tour_that_begins_at_the_station_begins_on_the_charger(action):
    m = Mission()
    m.on_places([*EVERYWHERE, DOCK])
    m.on_battery(0.9, charging=True)
    effects = m.on_command(action, stops=["charging station", "area A", "area B"])
    assert isinstance(goal(effects), Undock) and m.place == "area A"
    last = ("area B", "charging station") if action == Action.PATROL else ("area B",)
    assert m.remaining == last


@pytest.mark.parametrize("arrived", [False, True])
def test_stop_forgets_a_patrol_that_charging_put_off(arrived):
    m, _ = patrolling()
    m.on_battery(0.19, charging=False)
    if arrived:
        dock_succeeds(m)
    m.on_command(Action.STOP)
    assert (m.state, m.remaining) == (State.IDLE, ()) and m._interrupted is None
    assert goal(m.on_battery(1.0, charging=arrived)) is None
    assert goal(m.on_command(Action.RESUME)) is None and m.state == State.IDLE


def test_pause_on_the_way_to_the_charger_keeps_the_patrol():
    m, _ = patrolling()
    m.on_battery(0.19, charging=False)
    m.on_command(Action.PAUSE)
    assert m.on_battery(0.18, charging=False) == []
    assert isinstance(goal(m.on_command(Action.RESUME)), Dock)
    effects = charge_up(m)
    effects = m.on_undock_done(goal(effects).token, Outcome.SUCCEEDED)
    assert goal(effects).place == AREA_B and m.remaining == ("area D", "area A")


def test_pause_while_charging_keeps_the_robot_there():
    m, _ = patrolling()
    m.on_battery(0.19, charging=False)
    dock_succeeds(m)
    assert "go on with the patrol" in said(m.on_command(Action.STATUS))
    assert "until you tell me" in said(m.on_command(Action.PAUSE)) and m.state == State.CHARGING
    effects = m.on_battery(1.0, charging=True)
    assert goal(effects) is None and "go on with the patrol" in said(effects)
    assert (m.state, m.remaining) == (State.PAUSED, ("area D", "area A"))
    effects = m.on_command(Action.RESUME)
    effects = m.on_undock_done(goal(effects).token, Outcome.SUCCEEDED)
    assert goal(effects).place == AREA_B and m.remaining == ("area D", "area A")


def test_a_patrol_can_be_carried_on_after_docking_failed():
    m, _ = patrolling()
    effects = m.on_battery(0.19, charging=False)
    effects = m.on_dock_done(goal(effects).token, Outcome.FAILED)
    effects = m.on_dock_done(goal(effects).token, Outcome.FAILED)
    assert m.state == State.FAILED and "go on with the patrol" in said(effects)
    effects = m.on_command(Action.RESUME)
    assert goal(effects).place == AREA_B and m.remaining == ("area D", "area A")


@pytest.mark.parametrize("command", [(Action.CHARGE,), (Action.GO_TO, "area A")])
def test_a_new_command_forgets_a_patrol_that_charging_put_off(command):
    m, _ = patrolling()
    m.on_battery(0.19, charging=False)
    m.on_command(Action.PAUSE)
    m.on_command(*command)
    assert m.remaining == () and m._interrupted is None


@pytest.mark.parametrize("stops", [("area A", "charge"), ("charge", "area B")])
def test_charging_and_places_in_one_order_get_an_answer_and_nothing_else(stops):
    m = navigating()
    effects = m.on_command(Action.UNKNOWN, confidence=0.6, stops=stops)
    assert "One at a time" in said(effects) and goal(effects) is None
    assert (m.state, m.place) == (State.NAVIGATING, "area A")


# -- deliveries, stopping and the battery ---------------------------------------------------------

PLATE = Place("charging station", -3, 0, 0.0)


def picked_up():
    """On the way to area B with the red box, a dock is known."""
    m = with_arm()
    m.on_dock(PLATE)
    go = only(m.on_command(Action.DELIVER, "area B", item="red box"), Navigate)
    pick = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    m.on_arm("red box")
    return m, only(m.on_handle_done(pick.token, Outcome.SUCCEEDED), Navigate)


def test_stop_clears_a_delivery_for_good():
    m, go = picked_up()
    assert m.on_command(Action.STOP) == [Cancel(everything=True), Say("Stopping.")]
    assert m.state == State.IDLE
    assert m.on_navigate_done(go.token, Outcome.SUCCEEDED) == []
    assert m.on_command(Action.RESUME) == [Say("There's nothing to resume.")]
    # The box is still held, and the next order is about it again.
    assert only(m.on_command(Action.DELIVER, "area B"), Navigate).place.name == "area B"


def test_pause_keeps_a_delivery_with_the_box_in_the_grip():
    m, _ = picked_up()
    assert Cancel() in m.on_command(Action.PAUSE)
    go = only(m.on_command(Action.RESUME), Navigate)
    assert go.place.name == "area B"
    put = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    assert (put.pick, put.item) == (False, "red box")


def test_a_low_battery_waits_until_the_box_is_delivered():
    m, go = picked_up()
    (warning,) = m.on_battery(0.15, False)
    assert "finish with the red box first, then charge" in warning.text
    assert m.on_battery(0.14, False) == [] and m.state == State.NAVIGATING
    put = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    assert m.on_battery(0.13, False) == [] and m.state == State.HANDLING
    m.on_arm("")
    m.on_handle_done(put.token, Outcome.SUCCEEDED)
    assert only(m.on_battery(0.12, False), mission.Dock)
    assert m.state == State.DOCKING


def test_a_low_battery_and_a_pause_with_the_box_in_the_grip():
    m, _ = picked_up()
    m.on_command(Action.PAUSE)
    m.on_battery(0.15, False)
    assert m.state == State.PAUSED
    assert only(m.on_command(Action.RESUME), Navigate).place.name == "area B"


def test_a_low_battery_before_the_pick_puts_the_delivery_off():
    m = with_arm()
    m.on_dock(PLATE)
    m.on_command(Action.DELIVER, "area B", item="red box")
    dock = only(m.on_battery(0.15, False), mission.Dock)
    m.on_dock_done(dock.token, Outcome.SUCCEEDED)
    m.on_battery(0.5, True)
    (full,) = m.on_battery(1.0, True)
    assert "Tell me to carry on and I'll go on with the red box." in full.text
    leave = only(m.on_command(Action.RESUME), mission.Undock)
    go = only(m.on_undock_done(leave.token, Outcome.SUCCEEDED), Navigate)
    assert go.place.name == mission.PICKUP
    assert only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle).item == "red box"


@pytest.mark.parametrize("holding", ["", "red box"])
def test_a_delivery_from_the_charger_undocks_first(holding):
    m = with_arm(holding)
    m.on_battery(0.9, True)
    leave = only(m.on_command(Action.DELIVER, "area B", item="red box"), mission.Undock)
    go = only(m.on_undock_done(leave.token, Outcome.SUCCEEDED), Navigate)
    assert go.place.name == ("area B" if holding else mission.PICKUP)


def test_putting_down_on_the_charger_undocks_first():
    m = with_arm("red box")
    m.on_battery(0.9, True)
    leave = only(m.on_command(Action.DELIVER), mission.Undock)
    put = only(m.on_undock_done(leave.token, Outcome.SUCCEEDED), mission.Handle)
    assert (put.pick, put.item, put.place) == (False, "red box", None)
    assert m.on_handle_done(put.token, Outcome.SUCCEEDED) == [Say("The red box is on the floor.")]


@pytest.mark.parametrize("make", [navigating, exploring, idle])
def test_a_failed_navigation_ends_the_task_and_is_said(make):
    m = make()
    effects = m.on_navigation(False)
    assert Cancel(everything=True) in effects and "has failed" in said(effects)
    assert m.state == State.FAILED and m.detail == "navigation failed"
    assert m.on_navigation(False) == []  # once
    for action in (Action.GO_TO, Action.EXPLORE, Action.RESUME, Action.CHARGE):
        effects = m.on_command(action, "area A")
        assert goal(effects) is None and "restarted" in said(effects)
    assert "can't drive" in said(m.on_command(Action.STATUS))
    assert said(m.on_command(Action.STOP)) == "Stopping."

    assert said(m.on_navigation(True)) == "My navigation works again."
    assert goal(m.on_command(Action.GO_TO, "area A")) is not None


def test_a_low_battery_sends_nobody_off_while_navigation_is_down():
    m = fresh()
    m.on_dock(DOCK)
    m.on_navigation(False)
    assert goal(m.on_battery(0.1, False)) is None


def test_a_blind_robot_waits_and_then_carries_on():
    m = navigating()
    assert [type(e) for e in m.on_blind(True)] == [Cancel]
    assert m.state == State.PAUSED
    assert goal(m.on_command(Action.RESUME)) is None
    assert goal(m.on_blind(False)) is not None


@pytest.mark.parametrize("command", [Action.STOP, Action.PAUSE])
def test_it_does_not_carry_on_against_the_users_word(command):
    m = navigating()
    m.on_blind(True)
    m.on_command(command)
    assert goal(m.on_blind(False)) is None


def test_nothing_happens_to_a_robot_that_was_standing():
    m = idle()
    assert m.on_blind(True) == []
    assert goal(m.on_command(Action.GO_TO, "area A")) is None
    assert m.on_blind(False) == []


# -- surprises: the box is moved or pulled away ---------------------------------------------------

AGAIN, ELSEWHERE = mission.Advice.LOOK_AGAIN, mission.Advice.LOOK_ELSEWHERE


def picking():
    m = with_arm()
    m.on_dock(PLATE)
    go = only(m.on_command(Action.DELIVER, "area B", item="red box"), Navigate)
    return m, only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)


def test_a_box_that_was_moved_is_looked_for_again_on_the_table():
    m, pick = picking()
    assert not pick.last
    missed = "the red box isn't where I saw it"
    say, again = m.on_handle_done(pick.token, Outcome.FAILED, missed, AGAIN)
    assert say == Say("The red box isn't where I saw it. Looking again.")
    assert (again.pick, again.here, again.place.name) == (True, False, mission.PICKUP)
    go = only(m.on_handle_done(again.token, Outcome.SUCCEEDED), Navigate)
    assert go.place.name == "area B"


def test_two_retries_then_it_gives_up_politely():
    m, pick = picking()
    lost = (Outcome.FAILED, "I lost the red box", AGAIN)
    pick = only(m.on_handle_done(pick.token, *lost), mission.Handle)
    assert not pick.last
    pick = only(m.on_handle_done(pick.token, *lost), mission.Handle)
    assert pick.last
    (say,) = m.on_handle_done(pick.token, Outcome.FAILED, "I lost the red box", AGAIN)
    assert say.text == "I lost the red box. Sorry, I give up on the red box after 3 tries."
    assert m.state == State.FAILED
    # A new order has all its tries again.
    go = only(m.on_command(Action.DELIVER, "area B", item="red box"), Navigate)
    assert not only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle).last


def test_a_box_pulled_away_on_the_way_is_looked_for_there_then_on_the_table():
    m, _ = picked_up()
    cancel, say, search = m.on_arm("")
    assert (cancel, say) == (Cancel(), Say("I lost the red box. Looking again."))
    assert (search.pick, search.here, search.place, m.state) == (True, True, None, State.HANDLING)
    gone = "I can't find the red box here"
    say, go = m.on_handle_done(search.token, Outcome.FAILED, gone, ELSEWHERE)
    assert say == Say("I can't find the red box here. I'll look on the table.")
    assert go.place.name == mission.PICKUP
    pick = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    assert (pick.pick, pick.here, pick.last) == (True, False, True)


def test_a_box_lost_while_putting_it_down_is_looked_for_there():
    m, go = picked_up()
    put = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    m.on_arm("")
    search = only(
        m.on_handle_done(put.token, Outcome.FAILED, "I lost the red box", AGAIN), mission.Handle
    )
    assert (search.pick, search.here) == (True, True)
    m.on_arm("red box")
    assert only(m.on_handle_done(search.token, Outcome.SUCCEEDED), Navigate).place.name == "area B"


@pytest.mark.parametrize("pause", [False, True])
def test_a_box_lost_after_put_it_down_is_put_down_once_it_is_found(pause):
    m = with_arm("red box")
    put = only(m.on_command(Action.DELIVER), mission.Handle)
    assert not put.pick
    m.on_arm("")
    lost = (Outcome.FAILED, "I lost the red box", AGAIN)
    search = only(m.on_handle_done(put.token, *lost), mission.Handle)
    if pause:
        m.on_command(Action.PAUSE)
        search = only(m.on_command(Action.RESUME), mission.Handle)
    assert (search.pick, search.here) == (True, True)
    m.on_arm("red box")
    effects = m.on_handle_done(search.token, Outcome.SUCCEEDED)
    assert "Where should I take it" not in said(effects)
    down = only(effects, mission.Handle)
    assert (down.pick, down.place) == (False, None)
    m.on_arm("")
    assert said(m.on_handle_done(down.token, Outcome.SUCCEEDED)) == "The red box is on the floor."
    # Only for that order: the next one keeps the box in the hand.
    go = only(m.on_command(Action.DELIVER, item="red box"), Navigate)
    pick = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    m.on_arm("red box")
    assert "Where should I take it" in said(m.on_handle_done(pick.token, Outcome.SUCCEEDED))


def test_a_toppled_box_is_not_tried_again():
    m, pick = picking()
    why = "the red box has fallen over, and I can't pick it up like that"
    assert m.on_handle_done(pick.token, Outcome.FAILED, why) == [Say(f"Sorry, {why}.")]


def test_stop_ends_the_retries():
    m, _ = picked_up()
    search = only(m.on_arm(""), mission.Handle)
    assert m.on_command(Action.STOP) == [Cancel(everything=True), Say("Stopping.")]
    assert m.on_handle_done(search.token, Outcome.FAILED, "x", AGAIN) == []
    assert m.state == State.IDLE
    assert m.on_command(Action.RESUME) == [Say("There's nothing to resume.")]


def test_pause_and_resume_while_looking_again():
    m, _ = picked_up()
    m.on_arm("")
    m.on_command(Action.PAUSE)
    again = only(m.on_command(Action.RESUME), mission.Handle)
    assert (again.pick, again.here) == (True, True)


def test_a_box_pulled_away_during_a_pause_is_looked_for_afterwards():
    m, _ = picked_up()
    m.on_command(Action.PAUSE)
    assert m.on_arm("") == [Say("I lost the red box.")]
    assert m.state == State.PAUSED
    assert only(m.on_command(Action.RESUME), mission.Handle).here


def test_a_low_battery_waits_for_the_search_too():
    m, _ = picked_up()
    m.on_arm("")
    (warning,) = m.on_battery(0.15, False)
    assert "finish with the red box first" in warning.text and m.state == State.HANDLING


def test_a_box_lost_on_another_errand_is_reported():
    m = with_arm("red box")
    m.on_command(Action.GO_TO, "area B")
    assert m.on_arm("") == [Say("I lost the red box.")]
    assert m.state == State.NAVIGATING


# -- other robots ---------------------------------------------------------------------------------


def test_waits_at_a_narrow_aisle_and_goes_on_by_itself():
    m = navigating()
    effects = m.on_traffic("robot two")
    assert Cancel() in effects and Say("I'm waiting for robot two.") in effects
    assert (m.state, m.detail) == (State.NAVIGATING, "waiting for robot two")
    assert m.on_traffic("robot two") == []  # told again and again
    (again,) = m.on_traffic("")
    assert again.place.name == "area A"
    assert m.on_traffic("") == []


def test_the_goal_given_up_for_waiting_changes_nothing():
    m = fresh()
    sent = goal(m.on_command(Action.GO_TO, "area A"))
    m.on_traffic("robot two")
    assert m.on_navigate_done(sent.token, Outcome.CANCELED) == []
    assert m.state == State.NAVIGATING


@pytest.mark.parametrize("action", [Action.STOP, Action.PAUSE])
def test_stop_and_pause_end_the_waiting(action):
    m = navigating()
    m.on_traffic("robot two")
    m.on_command(action)
    assert m.on_traffic("") == []
    assert m.state in (State.IDLE, State.PAUSED)


def test_who_has_nothing_to_do_does_not_wait():
    m = idle()
    assert m.on_traffic("robot two") == []
    assert m.state == State.IDLE


# -- a lifted robot -------------------------------------------------------------------------------


def test_a_lost_robot_drops_its_goal_and_does_not_drive():
    m = navigating()
    token = m._token
    assert [type(e) for e in m.on_lost(True)] == [Cancel]
    assert (m.state, m.detail) == (State.IDLE, "lost")
    assert m.on_navigate_done(token, Outcome.SUCCEEDED) == []
    for command in (Action.GO_TO, Action.EXPLORE, Action.RETURN_HOME, Action.RESUME):
        effects = m.on_command(command, "area A")
        assert goal(effects) is None and "don't know where I am" in said(effects)
    assert "Stopping." in said(m.on_command(Action.STOP))
    m.on_goods([mission.Place("gloves", 3.0, 1.0, 0.5)])
    assert goal(m.on_command(Action.UNKNOWN, "gloves", 0.65)) is None
    m.on_lost(False)
    assert goal(m.on_command(Action.GO_TO, "area A")) is not None


def test_goes_to_goods_the_inventory_has_seen():
    robot = mission.Mission()
    assert robot.on_command(mission.Action.UNKNOWN, "gloves", 0.65) == [
        mission.Say("I don't know a place called gloves.")
    ]
    robot.on_goods([mission.Place("gloves", 3.0, 1.0, 0.5)])
    effects = robot.on_command(mission.Action.UNKNOWN, "glove", 0.65)
    drive = next(e for e in effects if isinstance(e, mission.Navigate))
    assert (drive.place.name, drive.place.x, drive.place.y) == ("the gloves", 3.0, 1.0)
    assert mission.Say("Heading to the gloves.") in effects
    # The parser knows the name too, once the inventory has seen it.
    again = mission.Mission()
    again.on_goods([mission.Place("gloves", 3.0, 1.0, 0.5)])
    effects = again.on_command(mission.Action.GO_TO, "gloves", 0.95)
    assert mission.Say("Heading to the gloves.") in effects


# -- lost and blind at the same time --------------------------------------------------------------


def test_lifted_while_standing_for_a_sensor_it_does_not_carry_on():
    m = navigating()
    m.on_blind(True)
    assert m.state == State.PAUSED
    assert [type(e) for e in m.on_lost(True)] == [Cancel]
    assert m.on_blind(False) == []  # the goal means nothing from where it may be now
    assert (m.state, m.detail) == (State.IDLE, "lost")
    assert m.on_lost(False) == []
    assert goal(m.on_command(Action.GO_TO, "area A")) is not None


def test_a_sensor_back_does_not_let_a_lost_robot_drive():
    m = fresh()
    m.on_lost(True)
    assert m.on_blind(True) == []
    assert "don't know where I am" in said(m.on_command(Action.GO_TO, "area A"))
    assert m.on_blind(False) == []
    assert goal(m.on_command(Action.GO_TO, "area A")) is None


def test_found_again_while_a_sensor_is_missing_it_still_stands():
    m = fresh()
    m.on_blind(True)
    m.on_lost(True)
    m.on_lost(False)
    effects = m.on_command(Action.GO_TO, "area A")
    assert goal(effects) is None and "sensor is missing" in said(effects)


# -- a trip in the best order ---------------------------------------------------------------------


def test_a_trip_whose_order_is_open_is_left_to_rover_order():
    robot = idle()
    assert robot.on_command(Action.GO_TO, "area A", 0.9, ["area A", "area B"], "best") == []
    assert said(robot.on_command(Action.GO_TO, "area A", 0.2, ["area A", "area B"], "best"))


# -- a place was named, but no order understood ---------------------------------------------------

COFFEE = Place("coffee corner", 5.0, 2.0, 0.0, source=1)
GARBLED = "pilted the coffee corner."
QUESTION = "Did you mean I should go to coffee corner?"


def hear(m, words, now=0.0, action=Action.UNKNOWN, place=""):
    """What the parser passes on for `words`, by default that it understood nothing."""
    return m.on_command(action, place, 0.0 if action == Action.UNKNOWN else 0.9, (), "", words, now)


def knows_the_coffee_corner():
    m = Mission(signs=["area A", "area B"])
    m.on_places([HOME, AREA_A, COFFEE])
    return m


def asked():
    m = knows_the_coffee_corner()
    effects = hear(m, GARBLED, 100.0)
    assert said(effects) == QUESTION and goal(effects) is None
    return m


@pytest.mark.parametrize("yes", ["Yes.", "yes", "Yeah.", "Yes, please.", "Yes, go ahead.", "Ja."])
def test_after_a_garbled_order_a_clear_yes_drives(yes):
    m = asked()
    assert goal(hear(m, yes, 105.0)).place == COFFEE
    assert goal(hear(m, yes, 106.0)) is None, "one yes, one drive"


@pytest.mark.parametrize(
    "answer", ["No.", "Yes and no.", "Yeah, right.", "Yesterday.", "Maybe.", "Yes, but later."]
)
def test_anything_but_a_clear_yes_drops_the_question(answer):
    m = asked()
    assert goal(hear(m, answer, 102.0)) is None
    assert goal(hear(m, "Yes.", 103.0)) is None
    assert m.state == State.IDLE


@pytest.mark.parametrize("action", [a for a in Action if a != Action.UNKNOWN])
def test_stop_or_another_order_drops_the_question(action):
    m = asked()
    hear(m, "something else", 101.0, action, "area A")
    assert COFFEE not in [getattr(goal(hear(m, "Yes.", 102.0)), "place", None)]


def test_a_no_heard_as_the_name_of_a_place_does_not_drive():
    """With a north corner in the hall "No." came out as "North corner." in every third answer."""
    m = asked()
    m.on_places([HOME, AREA_A, COFFEE, Place("north corner", 1.0, 1.0, 0.0, source=1)])

    def north_corner(now):
        return m.on_command(Action.GO_TO, "north corner", 0.7, (), "", "North corner.", now)

    for now in (103.0, 106.0):
        assert north_corner(now) == [Say("Did you mean I should go to north corner?")]
    assert goal(north_corner(116.5)).place.name == "north corner", "with no question open: an order"


def test_a_whole_order_while_a_question_is_open_is_carried_out():
    effects = asked().on_command(Action.GO_TO, "area A", 0.95, (), "", "Go to area A.", 103.0)
    assert goal(effects).place == AREA_A


@pytest.mark.parametrize("now", [110.1, 500.0, 3.0])
def test_a_late_yes_or_one_after_the_clock_was_set_back_does_nothing(now):
    assert goal(hear(asked(), "Yes.", now)) is None


def test_a_yes_without_a_question_does_nothing():
    assert goal(hear(knows_the_coffee_corner(), "Yes.")) is None


def test_talk_about_a_place_leads_to_a_question_at_most():
    m = navigating()
    m.on_places([HOME, AREA_A, COFFEE])
    assert hear(m, "The coffee corner is nice.") == [Say(QUESTION)]
    assert (m.state, m.place) == (State.NAVIGATING, "area A"), "what it was doing goes on"


@pytest.mark.parametrize(
    "words",
    [
        "Pilted the coffee corner or area B.",
        "Not the coffee corner.",
        "You can't see the coffee corner.",
        "The coffee corners.",
        "Pilted the kitchen.",
        "",
    ],
)
def test_no_question_without_exactly_one_known_place(words):
    m = knows_the_coffee_corner()
    assert "didn't catch" in said(hear(m, words))
    assert goal(hear(m, "Yes.")) is None


def test_of_two_names_the_longer_one_was_said():
    m = knows_the_coffee_corner()
    m.on_places([HOME, COFFEE, Place("corner", 1.0, 1.0, 0.0, source=1)])
    assert said(hear(m, GARBLED)) == QUESTION


def test_it_asks_for_home_and_for_a_sign_not_seen_yet():
    m = knows_the_coffee_corner()
    assert said(hear(m, "Bilted home.")) == "Did you mean I should go home?"
    assert goal(hear(m, "Yes.")).place == HOME
    assert said(hear(m, "Good to area B.")) == "Did you mean I should go to area B?"
    assert goal(hear(m, "Yes.")).until_place == "area B"


def test_an_order_for_another_robot_drops_the_question():
    m = asked()
    m.on_other_order()
    assert goal(hear(m, "Yes.", 101.0)) is None


def test_hearing_itself_ask_changes_nothing():
    m = asked()
    assert hear(m, QUESTION, 102.0) == []
    # However the recogniser sets the punctuation, and whatever the parser makes of it.
    heard = "Did you mean I should. Go to coffee corner."
    assert hear(m, heard, 103.0, Action.GO_TO, "coffee corner") == []
    assert goal(hear(m, "Yes.", 104.0)).place == COFFEE


@pytest.mark.parametrize("trouble", ["on_lost", "on_blind"])
def test_a_yes_does_not_drive_a_robot_that_must_stand(trouble):
    m = asked()
    getattr(m, trouble)(True)
    assert goal(hear(m, "Yes.", 101.0)) is None


def test_a_yes_does_not_drive_without_navigation():
    m = asked()
    m.on_navigation(False)
    assert goal(hear(m, "Yes.", 101.0)) is None


def bringing_to_b():
    """The robot has the box and sets off to area B."""
    m = with_arm()
    go = only(m.on_command(Action.DELIVER, "area B", item="red box"), Navigate)
    pick = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    m.on_arm("red box")
    return m, only(m.on_handle_done(pick.token, Outcome.SUCCEEDED), Navigate)


def test_with_the_sign_not_readable_from_afar_it_drives_all_the_way_once():
    """The arm takes over early. It never builds by a direction it has not read from the sign."""
    m, go = bringing_to_b()
    m.on_distance(go.token, 3.0)
    put = only(m.on_distance(go.token, 0.4), mission.Handle)
    unread = Outcome.FAILED, "I can't read the sign", Advice.GO_CLOSER
    effects = m.on_handle_done(put.token, *unread)
    again = only(effects, Navigate)
    assert again.place == go.place and not said(effects)
    m.on_distance(again.token, 0.8)
    assert m.on_distance(again.token, 0.4) == []  # this time to the end
    put = only(m.on_navigate_done(again.token, Outcome.SUCCEEDED), mission.Handle)
    effects = m.on_handle_done(put.token, *unread)
    assert said(effects) == "Sorry, I can't read the sign." and m.state == State.FAILED


def test_no_room_at_the_area_is_the_end():
    m, go = bringing_to_b()
    put = only(m.on_navigate_done(go.token, Outcome.SUCCEEDED), mission.Handle)
    effects = m.on_handle_done(put.token, Outcome.FAILED, "there is no room")
    assert said(effects) == "Sorry, there is no room."
