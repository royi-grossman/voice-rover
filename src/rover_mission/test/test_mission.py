"""The state machine: every command in every state, then the event sequences."""

import pytest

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
