"""Following a person: whom, how closely, what happens when they are lost, and who has the say."""

import math

import pytest

from rover_mission.following import (
    BLIND_AFTER,
    FAR,
    NEAR,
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
    Action,
    Cancel,
    Explore,
    Mission,
    Navigate,
    Outcome,
    Place,
    Say,
    State,
)

START = Robot(0.0, 0.0, 0.0)
AREA_A = Place("area A", 3.0, 1.0, 1.5)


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
    effects = w.see(Person(9, 3.5, 0.8), robot=Robot(2.1, 0.0, 0.0))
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


# -- who has the say ----------------------------------------------------------------------------


def standing():
    w = World(Person(7, 1.5, 0.0))
    w.follow()
    w.see(Person(7, 1.5, 0.0))
    return w, None


@pytest.mark.parametrize("setup", [standing, chasing, searching, looking])
def test_stop_wins_in_every_phase(setup):
    w, running = setup()
    effects = w.mission.on_command(Action.STOP)
    assert effects == [Cancel(everything=True), Say("Stopping.")]
    assert w.mission.state == State.IDLE and w.mission.person == 0
    if running:
        assert w.mission.on_follow_done(running.token, Outcome.SUCCEEDED) == []
    assert w.see(Person(7, 4.0, 0.0)) == [] and w.see() == []


@pytest.mark.parametrize("setup", [standing, chasing, searching, looking])
@pytest.mark.parametrize("action,kind", [(Action.GO_TO, Navigate), (Action.EXPLORE, Explore)])
def test_a_new_command_ends_following(setup, action, kind):
    w, _ = setup()
    effects = w.mission.on_command(action, "area A" if action is Action.GO_TO else "")
    assert effects[0] == Cancel() and of(kind, effects)
    assert w.mission.person == 0 and w.see(Person(7, 4.0, 0.0)) == []


@pytest.mark.parametrize("setup", [standing, chasing, searching, looking])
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
