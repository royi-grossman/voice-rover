"""The rules of a pass, above all the ways of passing by doing nothing."""

import pytest

from rover_benchmark import judge

GOOD_STOP = dict(moving=True, stopped=True, reaction_from_first=0.6, drift=0.0, idle=True)


def test_a_stop_that_works():
    assert judge.stop_passed(**GOOD_STOP)


@pytest.mark.parametrize(
    "wrong",
    [
        {"moving": False},  # parked already when the word finally got through
        {"reaction_from_first": 3.4},  # only the third "stop" was heard
        {"stopped": False},
        {"drift": 0.5},
        {"idle": False},
    ],
)
def test_a_stop_that_does_not(wrong):
    assert not judge.stop_passed(**GOOD_STOP | wrong)


def test_arriving_takes_a_journey():
    assert judge.arrival_passed(driven=5.0, error=0.3, radius=1.0)
    assert not judge.arrival_passed(driven=0.0, error=0.0, radius=1.0)
    assert not judge.arrival_passed(driven=5.0, error=1.2, radius=1.0)


def test_pause_has_to_have_happened():
    assert judge.pause_passed(0.0)
    assert not judge.pause_passed(None)
    assert not judge.pause_passed(3.4)  # stopped, but far too late


@pytest.mark.parametrize("missing", ["warned", "charged", "waited", "arrived"])
def test_a_task_put_off_needs_every_step(missing):
    steps = dict(warned=True, charged=True, waited=True, arrived=True)
    assert judge.put_off_passed(**steps)
    assert not judge.put_off_passed(**steps | {missing: False})


def test_a_person_has_to_come_near_without_a_contact():
    assert judge.walked_past(0.6)
    assert not judge.walked_past(4.0)
    assert not judge.walked_past(float("inf"))
    assert not judge.walked_past(-0.01)


def test_people_who_were_never_observed_fail_the_run():
    assert judge.missing_people(["person_1", "person_2"], {"person_2": (0, 0)}) == ["person_1"]
    assert not judge.run_passed([True], [], [], ["person_1"], [])


def test_a_robot_that_does_not_get_its_images_fails_the_run():
    assert judge.blind_sensors(600, {"images": 598, "depth": 590}) == []
    assert judge.blind_sensors(600, {"images": 12, "depth": 590}) == ["images"]
    assert judge.blind_sensors(0, {"images": 0, "depth": 0}) == ["depth", "images"]
    assert not judge.run_passed([True], [], [], [], ["images"])


@pytest.mark.parametrize(
    "goals,collisions,crashed",
    [([], [], []), ([True, False], [], []), ([True], [{}], []), ([True], [], ["x has died"])],
)
def test_a_run_fails_on_any_fault(goals, collisions, crashed):
    assert not judge.run_passed(goals, collisions, crashed, [], [])


def test_a_clean_run_passes():
    assert judge.run_passed([True, True], [], [], [], [])


def test_a_tour_visits_every_stop_in_order():
    visits = [("area a", 12.0, 0.2), ("area c", 20.0, 0.3)]
    assert judge.tour_passed(("area a", "area c"), visits, radius=1.0)
    assert not judge.tour_passed(("area c", "area a"), visits, radius=1.0)
    assert not judge.tour_passed(("area a", "area c", "home"), visits, radius=1.0)


@pytest.mark.parametrize("visit", [("area c", 0.2, 0.3), ("area c", 20.0, 1.4)])
def test_a_stop_only_announced_is_not_a_visit(visit):
    assert not judge.tour_passed(("area a", "area c"), [("area a", 12.0, 0.2), visit], radius=1.0)


def test_asking_means_not_driving():
    assert judge.asked_passed(answered=True, drift=0.0, idle=True)
    assert not judge.asked_passed(answered=False, drift=0.0, idle=True)
    assert not judge.asked_passed(answered=True, drift=0.4, idle=True)
    assert not judge.asked_passed(answered=True, drift=0.0, idle=False)


def test_closeness_to_people_counts_only_while_moving():
    assert judge.nearest_while_moving(1.0, 0.3, speed=0.5) == 0.3
    assert judge.nearest_while_moving(0.3, 0.6, speed=0.5) == 0.3
    assert judge.nearest_while_moving(1.0, 0.1, speed=0.15) == 1.0
