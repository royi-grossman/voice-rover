"""Following a person: whom, how closely, what happens when they are lost, and who has the say."""

import math

import pytest

from rover_mission.following import (
    BLIND_AFTER,
    FAR,
    NEAR,
    PATIENCE,
    SHORT,
    Chase,
    DriveTo,
    MoveGoal,
    Person,
    Robot,
    Turn,
    whereabouts,
)
from rover_mission.mission import (
    PICKUP,
    Action,
    Cancel,
    Dock,
    Explore,
    Handle,
    Mission,
    Navigate,
    Outcome,
    Place,
    Say,
    State,
    Undock,
)

START = Robot(0.0, 0.0, 0.0)
AREA_A = Place("area A", 3.0, 1.0, 1.5)
DOCK = Place("charging station", -1.0, 0.2, 1.57)
AHEAD = Person(7, 3.0, 0.0)


def said(effects):
    return " ".join(e.text for e in effects if isinstance(e, Say))


def of(kind, effects):
    return [e for e in effects if isinstance(e, kind)]


class World:
    """Feeds the mission with what the camera would report five times a second."""

    def __init__(self, *people, robot=START):
        self.mission, self.now, self.robot = Mission(), 10.0, robot
        self.mission.on_places([AREA_A])
        self.see(*people)

    def see(self, *people, robot=None):
        self.now += 0.2
        self.robot = robot or self.robot
        return self.mission.on_people(people, self.robot, self.now)

    def follow(self):
        return self.mission.on_command(Action.FOLLOW)


def chasing(*others):
    """The person 7 is 3 m ahead and the robot under way to them."""
    w = World(Person(7, 3.0, 0.0), *others)
    w.follow()
    (chase,) = of(Chase, w.see(Person(7, 3.0, 0.0), *others))
    return w, chase


def searching(*others):
    w, _ = chasing(*others)
    (drive,) = of(DriveTo, w.see(*others))
    return w, drive


def looking(*others):
    w, drive = searching(*others)
    (turn,) = of(Turn, w.mission.on_follow_done(drive.token, Outcome.SUCCEEDED))
    return w, turn


# -- whom ---------------------------------------------------------------------------------------


def test_the_nearest_person_in_front_is_followed_and_named():
    w = World(Person(1, 5.0, 0.0), Person(2, 1.8, 1.2), Person(3, -1.0, 0.0))
    effects = w.follow()
    assert said(effects) == "Following the nearest person on the left, two metres away."
    assert w.mission.person == 2 and w.mission.state == State.FOLLOWING


@pytest.mark.parametrize(
    "people",
    [
        [],
        [Person(1, -2.0, 0.0)],  # behind
        [Person(1, 9.0, 0.0)],  # too far to be meant
        [Person(1, 2.0, 0.0, unseen=1.5)],  # was there a moment ago
    ],
)
def test_with_nobody_in_view_it_says_so_and_stays(people):
    w = World(*people)
    assert w.follow() == [Say("I don't see anybody in front of me.")]
    assert w.mission.state == State.IDLE and w.see(*people) == []


def test_nobody_is_in_view_when_the_camera_has_fallen_silent():
    w = World(Person(1, 2.0, 0.0))
    w.mission.on_watch(w.now + BLIND_AFTER + 0.1)
    assert "don't see anybody" in said(w.follow())


def test_wording_of_a_position():
    assert whereabouts(Person(1, 2.1, 0.0), START) == "ahead, two metres away"
    assert whereabouts(Person(1, 0.8, -0.6), START) == "on the right, one metre away"


def test_asked_again_it_keeps_to_the_same_person_and_says_so():
    w, _ = chasing()
    effects = w.follow()
    assert "already following" in said(effects) and not of(Cancel, effects)


def test_asked_again_with_somebody_nearer_it_changes_and_says_so():
    w, _ = chasing()
    w.see(Person(7, 3.0, 0.0), Person(8, 2.0, 0.0))
    effects = w.follow()
    assert effects[0] == Cancel() and "Following the nearest person" in said(effects)
    assert w.mission.person == 8


# -- how closely --------------------------------------------------------------------------------


def test_the_goal_lies_short_of_the_person_and_moves_with_them():
    w, chase = chasing()
    assert (chase.x, chase.y, chase.yaw) == pytest.approx((3.0 - SHORT, 0.0, 0.0))
    (moved,) = w.see(Person(7, 3.5, 0.0))
    assert moved == MoveGoal(pytest.approx(3.5 - SHORT), 0.0, 0.0)


def test_it_stands_still_near_a_person_who_stands():
    w = World(Person(7, 1.5, 0.0))
    assert said(w.follow()).startswith("Following")
    for _ in range(20):
        assert w.see(Person(7, 1.5, 0.05)) == []
    assert w.mission.state == State.FOLLOWING and w.mission.distance == pytest.approx(1.5, abs=0.1)
    assert of(Chase, w.see(Person(7, FAR + 0.1, 0.0)))


def test_it_stops_when_the_person_comes_closer():
    w, chase = chasing()
    assert w.see(Person(7, NEAR - 0.05, 0.0)) == [Cancel()]
    assert w.mission.on_follow_done(chase.token, Outcome.CANCELED) == []
    assert w.mission.state == State.FOLLOWING
    assert w.see(Person(7, 0.8, 0.0)) == [], "and never backs off or pushes"


def test_arriving_is_not_the_end():
    w, chase = chasing()
    assert w.mission.on_follow_done(chase.token, Outcome.SUCCEEDED) == []
    assert w.see(Person(7, 3.0, 0.0), robot=Robot(1.6, 0.0, 0.0)) == []
    assert of(Chase, w.see(Person(7, 4.0, 0.0)))


def test_standing_it_turns_to_a_person_who_walks_round_it():
    w = World(Person(7, 1.5, 0.0))
    w.follow()
    (turn,) = w.see(Person(7, 0.9, 1.2))
    assert turn.angle == pytest.approx(math.atan2(1.2, 0.9))
    assert w.see(Person(7, 0.9, 1.2)) == [], "one turn at a time"
    w.mission.on_follow_done(turn.token, Outcome.SUCCEEDED)
    assert w.see(Person(7, 0.9, 1.2), robot=Robot(0, 0, 0.9)) == []


@pytest.mark.parametrize("outcome", [Outcome.FAILED, Outcome.SUCCEEDED])
def test_a_blocked_way_is_tried_again_and_then_reported(outcome):
    """Nav2 also reports success when it had no plan to follow."""
    w, chase = chasing()
    chases, effects = 0, []
    while w.mission.state == State.FOLLOWING and w.now < 60.0:
        assert w.mission.on_follow_done(chase.token, outcome) == []
        effects = w.see(Person(7, 3.0, 0.0))
        if started := of(Chase, effects):
            chase, chases = started[0], chases + 1
    assert "blocked" in said(effects) and w.mission.state == State.FAILED
    assert 10.0 < w.now - 10.0 < 12.0
    assert 12 <= chases <= 21, "about twice a second"


@pytest.mark.parametrize(
    ("vx", "vy", "gap"),
    [
        (0.0, 0.0, SHORT),
        (0.5, 0.0, SHORT - 0.4),
        (2.0, 0.0, SHORT - 0.45),  # running: not into their back
        (-0.5, 0.0, SHORT),  # towards the robot
        (0.0, 1.0, SHORT),  # across
        (0.1, 0.0, SHORT),  # noise of somebody who stands
    ],
)
def test_the_goal_leads_only_behind_somebody_who_walks_away(vx, vy, gap):
    w, _ = chasing()
    (goal,) = of(MoveGoal, w.see(Person(7, 3.0, 0.0, vx, vy)))
    assert (goal.x, goal.y) == pytest.approx((3.0 - gap, 0.0))


def test_it_does_not_turn_away_from_the_person():
    w, _ = chasing()
    person = Person(7, 3.0, 0.0)
    assert of(MoveGoal, w.see(person, robot=Robot(0, 0, 0.7)))
    halt, turn = w.see(person, robot=Robot(0, 0, 0.9))
    assert halt == Cancel() and turn.angle == pytest.approx(-0.9)
    assert w.see(person, robot=Robot(0, 0, 0.5)) == [], "until it faces them"
    w.mission.on_follow_done(turn.token, Outcome.SUCCEEDED)
    assert of(Chase, w.see(person, robot=Robot(0, 0, 0.0)))


def test_a_robot_that_gets_nearer_is_not_blocked():
    w, chase = chasing()
    for step in range(200):
        w.mission.on_follow_done(chase.token, Outcome.SUCCEEDED)
        effects = w.see(Person(7, 3.0 + 0.1 * step, 0.0), robot=Robot(0.1 * step, 0.0, 0.0))
        (chase,) = of(Chase, effects) or (chase,)
    assert w.mission.state == State.FOLLOWING


# -- lost ---------------------------------------------------------------------------------------


def test_a_short_occlusion_is_nothing_to_talk_about():
    w, _ = chasing()
    for unseen in (0.2, 0.6, 1.2):
        assert not of(Say, w.see(Person(7, 3.0, 0.0, unseen=unseen)))


def test_lost_it_goes_there_looks_around_and_gives_up():
    w, _ = chasing()
    effects = w.see()
    assert effects[0] == Cancel() and "lost sight" in said(effects)
    (drive,) = of(DriveTo, effects)
    assert drive.x == pytest.approx(3.0 - SHORT), "not onto the spot, somebody may stand there"
    assert w.see() == []
    (turn,) = w.mission.on_follow_done(drive.token, Outcome.SUCCEEDED)
    assert abs(turn.angle) == pytest.approx(math.tau)
    assert w.mission.detail == "looking for the person"
    effects = w.mission.on_follow_done(turn.token, Outcome.SUCCEEDED)
    assert "can't find" in said(effects)
    assert w.mission.state == State.FAILED and w.mission.person == 0
    assert w.see(Person(7, 3.0, 0.0)) == [], "and it does not start again by itself"


def test_it_looks_first_to_the_side_the_person_went():
    for vy in (0.6, -0.6):
        w = World(Person(7, 1.5, 0.0, vy=vy))
        w.follow()
        w.see(Person(7, 1.5, 0.0, vy=vy))
        (turn,) = of(Turn, w.see())
        assert math.copysign(1, turn.angle) == math.copysign(1, vy)


def test_found_again_it_goes_on():
    w, _ = searching()
    effects = w.see(Person(7, 4.0, 0.0))
    assert effects[0] == Cancel() and "There you are" in said(effects) and of(Chase, effects)


def test_a_prediction_is_not_a_find():
    w, _ = searching()
    assert w.see(Person(7, 3.0, 0.0, unseen=0.4)) == []


def test_a_new_track_where_the_person_was_lost_is_followed_but_not_silently():
    w, _ = looking()
    effects = w.see(Person(9, 3.8, 0.8), robot=Robot(2.1, 0.0, 0.0))
    assert "I think I found the person again, on the left" in said(effects)
    assert of(Chase, effects) and w.mission.state == State.FOLLOWING
    assert w.mission.person == 9


@pytest.mark.parametrize(
    "people",
    [
        [Person(8, 3.0, 0.5)],  # was seen beside the person
        [Person(9, 8.0, 0.0)],  # too far from where the person was
        [Person(9, 3.5, 0.5), Person(10, 2.5, -0.5)],  # it could be either
    ],
)
def test_somebody_else_is_not_followed(people):
    w, turn = looking(Person(8, 5.0, 1.0))
    assert w.see(*people) == [] and w.mission.person == 7
    w.mission.on_follow_done(turn.token, Outcome.SUCCEEDED)
    assert w.mission.state == State.FAILED


def test_a_silent_camera_ends_it():
    w, _ = chasing()
    assert w.mission.on_watch(w.now + 1.0) == []
    effects = w.mission.on_watch(w.now + BLIND_AFTER + 0.1)
    assert effects[0] == Cancel() and "can't see" in said(effects)
    assert w.mission.state == State.FAILED


# -- somebody in between ------------------------------------------------------------------------


BLOCKER = Person(8, 1.2, 0.1)


def waiting():
    """Somebody has stepped between the robot and the person, 3 m ahead."""
    w, _ = chasing()
    assert not said(w.see(BLOCKER, Person(7, 3.0, 0.0, unseen=0.6)))
    effects = w.see(BLOCKER)
    assert effects == [Cancel(), Say("Somebody is standing between us. I'm waiting.")]
    assert w.mission.detail == "waiting for somebody to pass"
    return w, None


def test_it_waits_for_somebody_in_between_and_goes_on():
    w, _ = waiting()
    for _ in range(50):
        assert w.see(BLOCKER) == []
    effects = w.see(Person(8, 1.2, 1.5), Person(7, 3.0, 0.0))
    assert "There you are" in said(effects) and of(Chase, effects)


def test_the_person_may_come_back_with_a_new_track_but_the_other_is_never_followed():
    w, _ = waiting()
    assert w.see(Person(8, 2.8, 0.2)) == [], "walks up to where the person was"
    effects = w.see(Person(8, 1.2, 1.5), Person(9, 3.1, 0.1))
    assert "I think I found the person again, ahead" in said(effects) and w.mission.person == 9


def test_somebody_too_near_to_be_recognised_is_still_in_the_way():
    w, _ = chasing()
    assert "waiting" in said(w.see(Person(8, 0.7, 0.0)))
    for _ in range(40):
        assert w.see() == [], "the network does not see anybody at arm's length"
    effects = w.see(Person(7, 3.0, 0.0))
    assert "There you are" in said(effects)


def test_somebody_very_near_who_has_stepped_aside_is_out_of_the_way():
    w, _ = chasing()
    w.see(Person(8, 0.7, 0.0))
    w.see(Person(9, 0.9, 1.1))
    effects = [e for _ in range(8) for e in w.see()]
    assert "lost sight" in said(effects)


def blocked_for(seconds, *others):
    """The person is in view, but no way leads there. Whether it still follows them after that."""
    w, chase = chasing()
    for _ in range(round(seconds / 0.2)):
        if chase:
            w.mission.on_follow_done(chase.token, Outcome.FAILED)
        chase = next(iter(of(Chase, w.see(Person(7, 3.0, 0.0), *others))), None)
    return w.mission.state == State.FOLLOWING


def test_somebody_who_blocks_the_way_but_not_the_view_gets_the_same_time():
    assert blocked_for(9) and not blocked_for(11)
    assert blocked_for(PATIENCE, BLOCKER) and not blocked_for(PATIENCE + 11, BLOCKER)


def test_the_time_spent_waiting_does_not_count_as_blocked():
    w, chase = chasing()
    w.mission.on_follow_done(chase.token, Outcome.FAILED)
    for _ in range(60):
        w.see(BLOCKER)
    effects = [*w.see(Person(7, 3.0, 0.0)), *w.see(Person(7, 3.0, 0.0))]
    assert "There you are" in said(effects) and "blocked" not in said(effects)
    assert w.mission.state == State.FOLLOWING


def test_somebody_who_steps_in_unseen_until_then_is_not_followed_either():
    w, _ = chasing()
    assert "waiting" in said(w.see(Person(9, 1.8, 0.0)))
    assert w.see(Person(9, 3.0, 0.2)) == [] and w.mission.person == 7


def test_when_the_way_is_clear_and_the_person_gone_it_searches():
    w, _ = waiting()
    effects = []
    for _ in range(8):
        assert not effects
        effects = w.see(Person(8, 1.2, 1.5))
    assert "lost sight" in said(effects) and of(DriveTo, effects)


def test_it_does_not_wait_for_ever():
    w, _ = waiting()
    start = w.now
    while w.mission.detail != "looking for the person":
        effects = w.see(BLOCKER)
        assert w.now < start + PATIENCE + 1.0
    assert "lost sight" in said(effects) and w.now > start + PATIENCE - 1.0
    (drive,) = of(DriveTo, effects)
    (turn,) = w.mission.on_follow_done(drive.token, Outcome.SUCCEEDED)
    w.see(BLOCKER)
    assert "can't find" in said(w.mission.on_follow_done(turn.token, Outcome.SUCCEEDED))


def test_somebody_in_between_after_the_look_round_is_waited_for():
    w, turn = looking()
    w.see(BLOCKER)
    assert "waiting" in said(w.mission.on_follow_done(turn.token, Outcome.SUCCEEDED))
    assert w.mission.state == State.FOLLOWING


@pytest.mark.parametrize(
    "other", [Person(8, 1.2, 1.0), Person(8, 4.0, 0.0), Person(8, -1.0, 0.0)]
)  # beside the line, behind the person, behind the robot
def test_somebody_who_does_not_hide_the_person_is_no_reason_to_wait(other):
    w, _ = chasing()
    w.see(other, Person(7, 3.0, 0.0))
    assert "lost sight" in said(w.see(other))


def test_a_new_track_a_little_nearer_may_be_the_person():
    w, _ = waiting()
    effects = w.see(Person(8, 1.2, 1.5), Person(9, 2.3, 0.0))
    assert "I think I found the person again" in said(effects) and w.mission.person == 9


# -- who has the say ----------------------------------------------------------------------------


def standing():
    w = World(Person(7, 1.5, 0.0))
    w.follow()
    w.see(Person(7, 1.5, 0.0))
    return w, None


@pytest.mark.parametrize("setup", [standing, chasing, waiting, searching, looking])
def test_stop_wins_in_every_phase(setup):
    w, running = setup()
    effects = w.mission.on_command(Action.STOP)
    assert effects == [Cancel(everything=True), Say("Stopping.")]
    assert w.mission.state == State.IDLE and w.mission.person == 0
    if running:
        assert w.mission.on_follow_done(running.token, Outcome.SUCCEEDED) == []
    assert w.see(Person(7, 4.0, 0.0)) == [] and w.see() == []


@pytest.mark.parametrize("setup", [standing, chasing, waiting, searching, looking])
@pytest.mark.parametrize("action,kind", [(Action.GO_TO, Navigate), (Action.EXPLORE, Explore)])
def test_a_new_command_ends_following(setup, action, kind):
    w, _ = setup()
    effects = w.mission.on_command(action, "area A" if action is Action.GO_TO else "")
    assert effects[0] == Cancel() and of(kind, effects)
    assert w.mission.person == 0 and w.see(Person(7, 4.0, 0.0)) == []


@pytest.mark.parametrize("setup", [standing, chasing, waiting, searching, looking])
def test_pause_and_carry_on(setup):
    w, running = setup()
    effects = w.mission.on_command(Action.PAUSE)
    assert Cancel() in effects and w.mission.state == State.PAUSED
    if running:
        assert w.mission.on_follow_done(running.token, Outcome.CANCELED) == []
    assert w.see(Person(7, 4.0, 0.0)) == [], "paused is paused"
    assert w.mission.on_watch(w.now + 60.0) == []
    assert said(w.mission.on_command(Action.RESUME)) == "Carrying on."
    w.now += 60.0
    assert of(Chase, w.see(Person(7, 4.0, 0.0)))


def test_carrying_on_after_the_person_has_left_means_looking_for_them():
    w, _ = chasing()
    w.mission.on_command(Action.PAUSE)
    w.see()
    w.mission.on_command(Action.RESUME)
    assert of(DriveTo, w.see())


def test_following_replaces_a_drive():
    w = World(Person(7, 3.0, 0.0))
    w.mission.on_command(Action.GO_TO, "area A")
    assert w.follow()[0] == Cancel()
    assert w.mission.place == "" and w.mission.state == State.FOLLOWING


def test_cancelled_elsewhere_is_not_fought():
    w, chase = chasing()
    assert w.mission.on_follow_done(chase.token, Outcome.CANCELED) == []
    assert w.mission.state == State.IDLE and w.see(Person(7, 4.0, 0.0)) == []


def test_status_says_what_it_is_doing():
    w, _ = chasing()
    ask = lambda: said(w.mission.on_command(Action.STATUS))  # noqa: E731
    assert ask() == "I'm following the person ahead, three metres away."
    w.see()
    assert ask() == "I'm looking for the person I was following."
    w.mission.on_command(Action.PAUSE)
    assert ask() == "I'm paused. I was following somebody."


# -- battery and charger ------------------------------------------------------------------------


def at_the_charger(level=0.5):
    w = World(AHEAD)
    w.mission.on_dock(DOCK)
    (dock,) = of(Dock, w.mission.on_command(Action.CHARGE))
    w.mission.on_battery(level, charging=True)
    w.mission.on_dock_done(dock.token, Outcome.SUCCEEDED)
    assert w.mission.state == State.CHARGING
    return w


def paused():
    w, _ = chasing()
    w.mission.on_command(Action.PAUSE)
    return w, None


@pytest.mark.parametrize("before", [chasing, searching, looking])
def test_a_low_battery_ends_following_and_says_so(before):
    w, _ = before()
    w.mission.on_dock(DOCK)
    effects = w.mission.on_battery(0.19, charging=False)
    assert effects[0] == Cancel() and of(Dock, effects)
    assert "low, at 19 percent" in said(effects) and "stopped following" in said(effects)
    assert (w.mission.state, w.mission.person) == (State.DOCKING, 0)
    assert w.see(AHEAD) == [], "seeing the person again changes nothing"


def test_once_charged_it_does_not_look_for_somebody_from_long_ago():
    w, _ = chasing()
    w.mission.on_dock(DOCK)
    (dock,) = of(Dock, w.mission.on_battery(0.19, charging=False))
    w.mission.on_battery(0.3, charging=True)
    w.mission.on_dock_done(dock.token, Outcome.SUCCEEDED)
    assert w.mission.on_battery(1.0, charging=True) == [Say("I'm fully charged.")]
    assert "nothing to resume" in said(w.mission.on_command(Action.RESUME))


def test_a_low_battery_without_a_known_station_only_warns():
    w, _ = chasing()
    assert "don't know where" in said(w.mission.on_battery(0.19, charging=False))
    assert w.mission.state == State.FOLLOWING and of(MoveGoal, w.see(AHEAD))
    w.mission.on_dock(DOCK)
    assert of(Dock, w.mission.on_battery(0.19, charging=False)), "until it has seen the sign"


def test_a_low_battery_while_paused_waits_and_then_goes_first():
    w, _ = paused()
    w.mission.on_dock(DOCK)
    effects = w.mission.on_battery(0.19, charging=False)
    assert not of(Dock, effects) and w.mission.state == State.PAUSED
    effects = w.mission.on_command(Action.RESUME)
    assert of(Dock, effects) and "stopped following" in said(effects)


def test_following_ordered_on_a_low_battery_has_the_last_word():
    w = World(AHEAD)
    w.mission.on_dock(DOCK)
    w.mission.on_battery(0.5, charging=False)
    w.mission.on_command(Action.STOP)
    w.mission.on_battery(0.19, charging=False)
    w.follow()
    assert w.mission.on_battery(0.18, charging=False) == []
    (chase,) = of(Chase, w.see(AHEAD))
    assert w.mission.state == State.FOLLOWING
    w.mission.on_follow_done(chase.token, Outcome.SUCCEEDED)
    w.mission.on_watch(w.now + BLIND_AFTER + 0.1)
    assert w.mission.state == State.FAILED
    assert of(Dock, w.mission.on_battery(0.18, charging=False)), "charges once it is over"


def test_setting_off_from_the_charger_undocks_first():
    w = at_the_charger()
    effects = w.follow()
    (undock,) = of(Undock, effects)
    assert "Following the person ahead, three metres away." in said(effects)
    assert w.mission.state == State.UNDOCKING
    assert "already following" in said(w.follow())
    assert w.see(AHEAD) == [], "not while it is still on the plate"
    w.mission.on_battery(0.5, charging=False)
    assert w.mission.on_undock_done(undock.token, Outcome.SUCCEEDED) == []
    assert (w.mission.state, w.mission.person) == (State.FOLLOWING, 7)
    assert of(Chase, w.see(AHEAD))


def test_somebody_who_leaves_while_it_undocks_is_looked_for():
    w = at_the_charger()
    (undock,) = of(Undock, w.follow())
    w.see()
    w.mission.on_battery(0.5, charging=False)
    w.mission.on_undock_done(undock.token, Outcome.SUCCEEDED)
    assert "lost sight" in said(w.see())


def test_pause_while_leaving_the_charger_keeps_the_person_in_mind():
    w = at_the_charger()
    w.follow()
    w.mission.on_command(Action.PAUSE)
    assert (w.mission.state, w.mission.person) == (State.PAUSED, 7)
    assert of(Undock, w.mission.on_command(Action.RESUME)), "still on the plate"


def test_a_charger_it_cannot_leave_ends_following():
    w = at_the_charger()
    (undock,) = of(Undock, w.follow())
    (undock,) = of(Undock, w.mission.on_undock_done(undock.token, Outcome.FAILED))
    assert "can't get off" in said(w.mission.on_undock_done(undock.token, Outcome.FAILED))
    assert w.mission.person == 0 and w.see(AHEAD) == []


@pytest.mark.parametrize("before", [chasing, searching, looking, paused])
def test_stop_forgets_the_person(before):
    w, _ = before()
    assert w.mission.on_command(Action.STOP)[0] == Cancel(everything=True)
    assert (w.mission.state, w.mission.person) == (State.IDLE, 0)
    assert w.see(AHEAD) == []
    assert "nothing to resume" in said(w.mission.on_command(Action.RESUME))


@pytest.mark.parametrize("action", [Action.GO_TO, Action.EXPLORE, Action.PATROL, Action.CHARGE])
def test_every_new_task_ends_following(action):
    w, _ = chasing()
    w.mission.on_places([AREA_A, Place("area B", 1.0, 1.0, 0.0)])
    place = "area A" if action == Action.GO_TO else ""
    assert w.mission.on_command(action, place)[0] == Cancel()
    assert w.mission.person == 0 and w.see(AHEAD) == []


def test_following_ends_a_patrol():
    w = World(AHEAD)
    w.mission.on_places([AREA_A, Place("area B", 1.0, 1.0, 0.0)])
    w.mission.on_command(Action.PATROL)
    assert w.follow()[0] == Cancel() and w.mission.remaining == ()


# -- the arm ------------------------------------------------------------------------------------

BOX = "red box"


def with_a_box():
    """A box from an earlier order is still between the fingers, and the person 3 m ahead."""
    w = World(AHEAD)
    w.mission.on_places([AREA_A, Place(PICKUP, 1.0, 1.0, 0.0)])
    w.mission.on_dock(DOCK)
    w.mission.on_arm(BOX)
    return w


def delivering():
    """On the way to area A with the box in the grip."""
    w = with_a_box()
    (drive,) = of(Navigate, w.mission.on_command(Action.DELIVER, "area A"))
    return w, drive


def test_it_follows_with_a_box_in_the_grip():
    w = with_a_box()
    assert "Following the person" in said(w.follow())
    effects = w.see(AHEAD)
    assert of(Chase, effects) and not of(Handle, effects)
    assert (w.mission.state, w.mission.holding) == (State.FOLLOWING, BOX)


def test_stop_while_following_with_a_box_leaves_it_in_the_grip():
    w = with_a_box()
    w.follow()
    w.see(AHEAD)
    assert w.mission.on_command(Action.STOP) == [Cancel(everything=True), Say("Stopping.")]
    assert w.see(AHEAD) == [] and w.mission.holding == BOX
    (drive,) = of(Navigate, w.mission.on_command(Action.DELIVER, "area A"))
    assert drive.place == AREA_A, "it need not go to the table for a box it holds"


def test_putting_the_box_down_ends_following():
    w = with_a_box()
    w.follow()
    w.see(AHEAD)
    effects = w.mission.on_command(Action.DELIVER)
    assert effects[0] == Cancel()
    (put,) = of(Handle, effects)
    assert (put.pick, put.item, w.mission.person) == (False, BOX, 0)


@pytest.mark.parametrize("before", [chasing, searching, looking, paused])
def test_a_delivery_ends_following(before):
    w, _ = before()
    w.mission.on_places([AREA_A, Place(PICKUP, 1.0, 1.0, 0.0)])
    w.mission.on_arm("")
    effects = w.mission.on_command(Action.DELIVER, "area A", item=BOX)
    (drive,) = of(Navigate, effects)
    assert (drive.place.name, w.mission.person) == (PICKUP, 0)
    assert w.see(AHEAD) == [] and w.mission.state == State.NAVIGATING


def test_a_delivery_it_cannot_do_changes_nothing():
    w, _ = chasing()
    assert "don't have an arm" in said(w.mission.on_command(Action.DELIVER, "area A", item=BOX))
    assert w.mission.person == 7 and of(MoveGoal, w.see(AHEAD))


def test_following_ends_a_delivery_and_keeps_the_box():
    w, drive = delivering()
    assert w.follow()[0] == Cancel()
    assert of(Chase, w.see(AHEAD))
    assert w.mission.on_navigate_done(drive.token, Outcome.SUCCEEDED) == [], "nothing is put down"
    assert (w.mission.state, w.mission.holding) == (State.FOLLOWING, BOX)


def test_a_low_battery_lets_a_delivery_finish_with_people_in_view():
    w, drive = delivering()
    assert "finish with the red box first" in said(w.mission.on_battery(0.19, charging=False))
    assert w.see(AHEAD) == [] and w.mission.state == State.NAVIGATING
    (put,) = of(Handle, w.mission.on_navigate_done(drive.token, Outcome.SUCCEEDED))
    w.mission.on_arm("")
    w.mission.on_handle_done(put.token, Outcome.SUCCEEDED)
    assert of(Dock, w.mission.on_battery(0.18, charging=False))


def test_a_low_battery_while_following_with_a_box_charges_with_it():
    """There is no place the box was meant for, so nothing to finish: as on any other drive."""
    w = with_a_box()
    w.follow()
    w.see(AHEAD)
    effects = w.mission.on_battery(0.19, charging=False)
    assert of(Dock, effects) and "stopped following" in said(effects)
    assert (w.mission.person, w.mission.holding) == (0, BOX)
