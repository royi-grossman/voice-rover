import math

import numpy as np

from rover_maps.core import Grid, Match
from rover_relocalise import core


def room():
    """A 6 x 4 m room, walls around, the eastern third not mapped."""
    cells = np.zeros((80, 120), np.int8)
    cells[0, :] = cells[-1, :] = cells[:, 0] = cells[:, -1] = 100
    return Grid(cells, 0.05, (0.0, 0.0))


def scan(pose, width=6.0, height=4.0, rays=180):
    """What a lidar at `pose` sees of the walls, as points in the robot's frame."""
    points = []
    for angle in np.linspace(-math.pi, math.pi, rays, endpoint=False):
        dx, dy = math.cos(angle + pose[2]), math.sin(angle + pose[2])
        ahead = []
        if dx:
            ahead.append(((width - 0.05 if dx > 0 else 0.05) - pose[0]) / dx)
        if dy:
            ahead.append(((height - 0.05 if dy > 0 else 0.05) - pose[1]) / dy)
        r = min(a for a in ahead if a > 0)
        points.append((r * math.cos(angle), r * math.sin(angle)))
    return np.array(points)


def test_fits_where_it_is_and_not_where_it_is_not():
    share, judged = core.agreement(room(), scan((2.0, 1.5, 0.3)), (2.0, 1.5, 0.3))
    assert share > 0.95 and judged > 150
    share, _ = core.agreement(room(), scan((4.0, 3.0, 2.0)), (2.0, 1.5, 0.3))
    assert share < 0.4


def test_unmapped_space_is_no_disagreement():
    grid = room()
    grid.cells[:, 80:] = -1
    share, judged = core.agreement(grid, scan((2.0, 1.5, 0.0)), (2.0, 1.5, 0.0))
    assert share > 0.95 and judged < 180


def test_something_in_free_space_counts_against():
    near = scan((3.0, 2.0, 0.0)) * 0.4
    share, judged = core.agreement(room(), near, (3.0, 2.0, 0.0))
    assert share < 0.1 and judged == 180


def test_the_alarm_needs_time_and_enough_rays():
    alarm = core.Alarm(below=0.5, seconds=1.5)
    assert not alarm.update(0.1, 100, 0.0)
    assert not alarm.update(0.1, 100, 1.0)
    assert not alarm.update(0.9, 100, 1.2)
    assert not alarm.update(0.1, 100, 2.0)
    assert alarm.update(0.1, 100, 3.6)
    assert not core.Alarm().update(0.0, 10, 100.0)


def test_history_gives_what_is_old_enough():
    history = core.History(age=4.0)
    assert history.before(10.0) is None
    for at in (0.0, 8.0, 16.0):
        history.add(at, at)
    assert history.before(17.0) == 8.0


def test_only_a_clear_and_repeated_answer_counts():
    good = Match(1.0, 2.0, 0.0, 0.9, 0.5)
    assert core.convincing(good, good)
    assert not core.convincing(good, Match(3.0, 2.0, 0.0, 0.9, 0.5))
    assert not core.convincing(good, Match(1.0, 2.0, 0.0, 0.9, 0.85))  # two alike spots
    assert not core.convincing(Match(1.0, 2.0, 0.0, 0.65, 0.1), good)


def test_says_where_it_is():
    places = [("home", 0.0, 0.0), ("area B", 10.0, 0.0)]
    assert core.whereabouts(9.0, 0.5, places) == "near area B"
    assert core.whereabouts(4.0, 0.0, places) == "4 metres from home"
