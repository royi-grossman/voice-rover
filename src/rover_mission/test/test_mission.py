"""The state machine: every command in every state, then the event sequences."""

import pytest

from rover_mission import mission
from rover_mission.mission import (
    Action,
    Cancel,
    Explore,
    Mission,
    Navigate,
    Outcome,
    Place,
    SaveHere,
    Say,
    State,
)

HOME = Place("home", 0.0, 0.0, 0.0, source=2)
AREA_A = Place("area A", 3.0, 1.0, 1.5)
AREA_C = Place("area C", -2.0, 1.0, 0.0)


def said(effects):
    return " ".join(e.text for e in effects if isinstance(e, Say))


def goal(effects):
    return next((e for e in effects if isinstance(e, Navigate | Explore)), None)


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


SETUPS = [idle, navigating, searching, exploring, paused, succeeded, failed]
BEFORE = {
    idle: State.IDLE,
    navigating: State.NAVIGATING,
    searching: State.EXPLORING,
    exploring: State.EXPLORING,
    paused: State.PAUSED,
    succeeded: State.SUCCEEDED,
    failed: State.FAILED,
}
# command -> state afterwards; None means the command leaves the state alone.
COMMANDS = {
    "go to known": ((Action.GO_TO, "area A"), State.NAVIGATING),
    "go to unseen": ((Action.GO_TO, "area D"), State.EXPLORING),
    "go nowhere": ((Action.GO_TO, ""), None),
    "return home": ((Action.RETURN_HOME, ""), State.NAVIGATING),
    "explore": ((Action.EXPLORE, ""), State.EXPLORING),
    "stop": ((Action.STOP, ""), State.IDLE),
    "remember": ((Action.REMEMBER, "kitchen"), None),
    "status": ((Action.STATUS, ""), None),
    "list": ((Action.LIST_PLACES, ""), None),
    "unknown": ((Action.UNKNOWN, ""), None),
}


@pytest.mark.parametrize("command", COMMANDS)
@pytest.mark.parametrize("setup", SETUPS)
def test_command_in_state(setup, command):
    m = setup()
    assert m.state == BEFORE[setup]
    (action, place), expected = COMMANDS[command]
    effects = m.on_command(action, place)
    assert m.state == (BEFORE[setup] if expected is None else expected)
    # The robot always answers: speech, or a request whose answer will be spoken.
    assert said(effects) or any(isinstance(e, SaveHere) for e in effects)


@pytest.mark.parametrize("setup", SETUPS)
@pytest.mark.parametrize("action", [Action.PAUSE, Action.RESUME])
def test_pause_and_resume_in_every_state(setup, action):
    m = setup()
    before = m.state
    effects = m.on_command(action)
    active = before in (State.NAVIGATING, State.EXPLORING)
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


def test_a_box_dropped_on_the_way_ends_the_delivery():
    m = with_arm("red box")
    m.on_command(Action.DELIVER, "area B", item="red box")
    effects = m.on_arm("")
    assert effects == [Cancel(), Say("Sorry, I dropped the red box.")]
    assert m.state == State.FAILED
    assert m.on_arm("") == []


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
