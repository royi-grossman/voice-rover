"""The judge of the person detector and tracker, on made-up situations."""

import math

import numpy as np
import pytest

from rover_benchmark.people_score import Camera, Score, Truth, blocked, true_box, visible
from rover_gazebo.layout import Box

# At the origin, 0.2 m high, looking along x.
AHEAD = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
CAMERA = Camera(280.0, 280.0, 400.0, 250.0, 800, 500, AHEAD, np.array([0.0, 0.0, 0.2]))
RACK = Box("rack", 2.0, 0.0, 0.0, 0.5, 1.0, 1.8)


def test_the_true_box_is_where_the_person_is():
    left, top, right, bottom = true_box(CAMERA, 4.0, 1.0)
    assert left < right < 400, "to the left"
    assert top < 250 < bottom < 280
    assert true_box(CAMERA, -4.0, 0.0) is None
    assert true_box(CAMERA, 1.0, 1.5) is None, "cut off at the side"


def test_what_stands_in_between_hides():
    person = Truth("a", 4.0, 0.0)
    assert blocked((0, 0), (4, 0), RACK) and not blocked((0, 0), (1, 0), RACK)
    assert not blocked((0, 0), (4, 4), RACK)
    assert not visible((0, 0), person, [RACK], [])
    assert visible((0, 0), person, [Box("pallet", 2.0, 0.0, 0.0, 1.0, 1.0, 0.14)], [])
    assert not visible((0, 0), person, [], [Truth("b", 2.0, 0.1)])
    assert visible((0, 0), person, [], [Truth("b", 2.0, 1.0), Truth("c", 5.0, 0.0)])


def test_found_missed_and_false_boxes():
    score = Score([])
    near, far = Truth("a", 2.5, 0.5), Truth("b", 7.0, -2.0)
    score.add_boxes(CAMERA, [near, far], [true_box(CAMERA, 2.5, 0.5), (700, 200, 740, 300)])
    report = score.report()
    assert report["detection_rate_by_distance_m"] == {
        "2-3": {"rate": 1.0, "of": 1},
        "6-8": {"rate": 0.0, "of": 1},
    }
    assert report["false_boxes"] == 1


def test_a_hidden_person_is_neither_missed_nor_false():
    score = Score([RACK])
    score.add_boxes(CAMERA, [Truth("a", 4.0, 0.6)], [])
    score.add_boxes(CAMERA, [Truth("a", 4.0, 0.6)], [(330, 150, 350, 200)])
    report = score.report()
    assert report["detection_rate_by_distance_m"] == {} and report["false_boxes"] == 0


def track(number, x, y, vx=0.0, unseen=0.0):
    return (number, x, y, vx, 0.0, unseen)


def test_errors_and_id_switches():
    score = Score([])
    for step in range(10):
        people = [Truth("a", 3.0, 0.1 * step, 0.5, 0.0), Truth("b", 5.0, -1.0)]
        # "a" changes its id half way; 9 is nobody.
        tracks = [track(1 if step < 5 else 3, 3.1, 0.1 * step, 0.7), track(2, 5.0, -1.0)]
        tracks += [track(9, 8.0, 3.0)] * (step == 7)
        score.add_tracks(0.2 * step, (0.0, 0.0), 8.0, CAMERA, people, tracks)
    report = score.report()
    assert report["position_error_by_distance_m"]["3-4"]["median"] == pytest.approx(0.1)
    assert report["velocity_error_walking_m_s"]["median"] == pytest.approx(0.2)
    assert report["velocity_error_standing_m_s"]["median"] == 0.0
    assert report["id_switches"] == 1 and score.switches[0][1:] == ("a", 1, 3)
    assert report["false_tracks"] == 1
    assert report["visible_people_with_a_track"] == 1.0


def test_a_new_id_after_a_long_absence_is_no_switch():
    score = Score([])
    person = [Truth("a", 3.0, 0.0)]
    score.add_tracks(0.0, (0.0, 0.0), 8.0, CAMERA, person, [track(1, 3.0, 0.0)])
    score.add_tracks(9.0, (0.0, 0.0), 8.0, CAMERA, person, [track(2, 3.0, 0.0)])
    assert score.report()["id_switches"] == 0 and score.returned == 1


def test_guesses_are_reported_apart():
    score = Score([])
    people = [Truth("a", 3.0, 0.0)]
    score.add_tracks(0, (0, 0), 8.0, CAMERA, people, [track(1, 3.4, 0.0, unseen=1.0)])
    report = score.report()
    assert report["position_error_m"] is None
    assert report["position_error_while_unseen_m"]["median"] == pytest.approx(0.4)
    assert math.isclose(report["visible_people_with_a_track"], 1.0)
