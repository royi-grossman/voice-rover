"""The tracker on made-up people whose true tracks are known."""

import itertools
import math

import numpy as np
import pytest

from rover_people.tracker import Detection, Settings, Tracker, assign

STEP = 0.2


def run(tracker, paths, seconds, hidden=lambda name, t: False, noise=0.0, seed=0, start=0.0):
    """Walks the people of `paths` (name -> function of time); returns [(t, tracks)]."""
    rng = np.random.default_rng(seed)
    history = []
    for i in range(round(seconds / STEP)):
        t = start + i * STEP
        seen = [
            Detection(*(np.array(path(t)) + rng.normal(0, noise, 2)), sigma=0.1)
            for name, path in paths.items()
            if not hidden(name, t)
        ]
        tracks = tracker.update(t, seen)
        history.append((t, [(p.id, *p.state, p.unseen) for p in tracks]))
    return history


def id_at(history_entry, position):
    t, tracks = history_entry
    near = [p[0] for p in tracks if math.dist(p[1:3], position(t)) < 0.5]
    assert len(near) == 1, f"t={t}: {tracks}"
    return near[0]


def test_assignment_is_the_cheapest_of_all():
    rng = np.random.default_rng(3)
    for rows, columns in ((1, 1), (2, 3), (4, 2), (5, 5), (3, 6)):
        for _ in range(20):
            cost = rng.uniform(0, 10, (rows, columns))
            pairs = assign(cost)
            assert len(pairs) == min(rows, columns)
            small, large = sorted((rows, columns))
            table = cost if rows <= columns else cost.T
            best = min(
                sum(table[i, j] for i, j in enumerate(order))
                for order in itertools.permutations(range(large), small)
            )
            assert sum(cost[pair] for pair in pairs) == pytest.approx(best)
    assert assign(np.empty((0, 3))) == []
    assert assign(np.empty((3, 0))) == []


def test_a_walking_person_gets_one_id_and_the_right_velocity():
    walk = lambda t: (0.7 * t, 0.2 * t)  # noqa: E731
    history = run(Tracker(), {"a": walk}, 6.0, noise=0.05)
    assert {p[0] for _, tracks in history for p in tracks} == {1}
    _, x, y, vx, vy, _ = history[-1][1][0]
    assert math.dist((x, y), walk(history[-1][0])) < 0.12
    assert (vx, vy) == pytest.approx((0.7, 0.2), abs=0.15)


def test_a_standing_person_does_not_drift():
    history = run(Tracker(), {"a": lambda t: (2.0, 1.0)}, 8.0, noise=0.05)
    speeds = [math.hypot(p[3], p[4]) for _, tracks in history[15:] for p in tracks]
    assert np.mean(speeds) < 0.12


def test_a_single_false_detection_is_nobody():
    tracker = Tracker()
    assert tracker.update(0.0, [Detection(1, 1, 0.1)]) == []
    for i in range(1, 6):
        assert tracker.update(i * STEP, []) == []


def test_people_who_cross_keep_their_ids():
    paths = {
        "a": lambda t: (-2.0 + 0.7 * t, 0.35),
        "b": lambda t: (2.0 - 0.6 * t, -0.35),
    }
    for seed in range(5):
        history = run(Tracker(), paths, 6.0, noise=0.04, seed=seed)
        for path in paths.values():
            assert id_at(history[4], path) == id_at(history[-1], path)
        assert len({p[0] for _, tracks in history for p in tracks}) == 2


def test_the_id_survives_a_short_occlusion_and_the_track_says_it_is_guessing():
    walk = lambda t: (0.6 * t, 0.0)  # noqa: E731
    hidden = lambda name, t: 2.0 <= t < 3.6  # noqa: E731
    history = run(Tracker(), {"a": walk}, 6.0, hidden, noise=0.04)
    assert {p[0] for _, tracks in history for p in tracks} == {1}
    during = [tracks[0][5] for t, tracks in history if 2.0 <= t < 3.5]
    assert during == sorted(during) and during[-1] > 1.0
    assert history[-1][1][0][5] == 0.0


def test_a_person_who_is_gone_is_forgotten_and_the_id_not_used_again():
    tracker = Tracker()
    run(tracker, {"a": lambda t: (1.0, 0.0)}, 2.0)
    assert [p.id for p in tracker.update(3.0, [])] == [1]
    assert tracker.update(2.0 + Settings().max_unseen + 0.5, []) == []
    history = run(tracker, {"b": lambda t: (1.0, 0.0)}, 2.0, start=10.0)
    assert history[-1][1][0][0] > 1


def test_someone_else_farther_away_does_not_take_over_a_lost_track():
    paths = {"a": lambda t: (2.0, 0.0), "b": lambda t: (2.0, 1.5)}
    hidden = lambda name, t: (name == "a") == (t >= 2.0)  # noqa: E731
    history = run(Tracker(), paths, 6.0, hidden, noise=0.03)
    first = id_at(history[8], paths["a"])
    assert id_at(history[-1], paths["b"]) != first


def test_an_image_that_comes_late_changes_nothing():
    tracker = Tracker()
    run(tracker, {"a": lambda t: (1.0, 0.0)}, 2.0)
    before = tracker.people[0].state.copy()
    tracker.update(0.5, [Detection(5.0, 5.0, 0.1)])
    assert tracker.people[0].state == pytest.approx(before)
