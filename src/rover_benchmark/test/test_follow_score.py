import math

import pytest

from rover_benchmark import judge
from rover_benchmark.follow_score import FollowScore, Leader, Stage, who


def walk(leader, seconds, x=0.0, y=0.0, yaw=0.0, dt=0.05, start=0.0):
    places = []
    for i in range(int(seconds / dt)):
        forward, turn = leader.command(x, y, yaw, start + i * dt)
        yaw += turn * dt
        x, y = x + forward * dt * math.cos(yaw), y + forward * dt * math.sin(yaw)
        places.append((x, y))
    return places


def test_the_leader_stands_until_told_and_rests_on_the_way():
    leader = Leader([Stage(1.0, 0.0, 0.5, rest=5.0), Stage(1.0, 1.0, 0.5)])
    assert set(walk(leader, 3.0)) == {(0.0, 0.0)}
    leader.walking = True
    places = walk(leader, 6.0)
    assert places[-1] == places[-60], "rests for 5 s"
    end = walk(leader, 20.0, *places[-1], start=6.0)[-1]
    assert leader.finished and math.dist(end, (1.0, 1.0)) < 0.3


def test_the_leader_does_not_walk_into_the_robot():
    leader = Leader([Stage(5.0, 0.0, 0.5)])
    leader.walking = True
    assert leader.command(1.0, 0.0, 0.0, 0.0, robot=(1.8, 0.0))[0] == 0.0 and leader.held
    assert leader.command(1.0, 0.0, 0.0, 0.1, robot=(0.2, 0.0))[0] == 0.5, "behind is no matter"


def test_who_a_track_stands_for():
    people = {"leader": (0.0, 0.0), "other": (3.0, 0.0)}
    assert who((0.4, 0.3), people) == "leader"
    assert who((2.2, 0.0), people) == "other"
    assert who((1.5, 5.0), people) == "nobody"
    assert who((0.0, 0.0), {}) == "nobody"


def good() -> FollowScore:
    score = FollowScore("leader")
    for i in range(100):
        score.add_target("leader" if i < 95 else "out of sight")
        score.add_distance(i * 0.2, 3.0 if i < 5 else 1.4, 0.0 if i > 50 else 0.5, 0.0)
    return score


@pytest.mark.parametrize(("robot", "held"), [((0.7, 0.2), True), ((0.2, 0.7), False)])
def test_a_person_stops_for_a_robot_ahead_and_walks_past_one_beside_them(robot, held):
    leader = Leader([Stage(5.0, 0.0, 0.5)])
    leader.walking = True
    assert (leader.command(0.0, 0.0, 0.0, 0.0, robot)[0] == 0.0) == held


def test_a_good_run_passes():
    report = good().report()
    assert report["right_person"] == 0.95 and report["out_of_sight"] == 0.05
    assert report["distance_min_m"] == report["distance_person_stands_m"] == 1.4
    assert judge.follow_passed(report)


def test_the_way_to_the_person_does_not_count_as_distance_kept():
    assert good().report()["distance_p90_m"] == 1.4


@pytest.mark.parametrize("somebody", ["other", "nobody"])
def test_a_moment_with_somebody_else_fails(somebody):
    score = good()
    score.add_target(somebody)
    assert not judge.follow_passed(score.report())


def test_too_close_fails():
    score = good()
    score.add_distance(30.0, 0.6, 0.5, 0.3)
    assert not judge.follow_passed(score.report())


def test_nothing_measured_fails():
    assert not judge.follow_passed(FollowScore("leader").report())


@pytest.mark.parametrize(("name", "passed"), [("out of sight", True), ("other", False)])
def test_somebody_in_between_may_hide_the_person_but_not_take_their_place(name, passed):
    score = good()
    for _ in range(60):
        score.add_target(name)
    assert not judge.follow_passed(score.report())
    assert judge.waiting_passed(score.report()) == passed


def test_a_search_has_to_be_announced_and_to_end():
    report = good().report()
    assert judge.search_passed(report, True, "found", False)
    assert judge.search_passed(report, True, "gave up", True)
    assert not judge.search_passed(report, True, "gave up", False)
    assert not judge.search_passed(report, False, "found", True)
    assert not judge.search_passed(report, True, "", True)


@pytest.mark.parametrize(("speed", "passed"), [(0.0, True), (0.1, False)])
def test_a_person_who_comes_up_must_find_the_robot_standing(speed, passed):
    score = FollowScore("leader")
    score.add_target("leader")
    score.add_distance(0.0, 1.5, 0.4, 0.3)
    score.add_distance(1.0, 0.9, 0.4, speed)
    assert judge.meeting_passed(score.report()) == passed
