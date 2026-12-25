"""The state machine: every command in every state, then the event sequences."""

import pytest

from rover_mission.mission import (
    Action,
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
