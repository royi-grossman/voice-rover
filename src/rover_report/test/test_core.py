import numpy as np
import pytest
from PIL import Image

from rover_report import core, render


def drive() -> core.Run:
    """Two seconds at 0.5 m/s, then standing; somebody stands at x = 2."""
    run = core.Run()
    for i in range(61):
        t = i * 0.1
        run.poses.append((t, 0.5 * min(t, 2.0), 0.0))
    run.people = [(t * 0.5, [(2.0, 0.0)]) for t in range(12)]
    run.status = [(0.0, core.NAVIGATING, "area A"), (2.5, core.IDLE, "")]
    run.stops = [1.95]
    run.words = [(1.95, "operator", "stop <now>")]
    return run


def test_distance_driven_and_closest_approach():
    s = core.summary(drive())
    assert s["metres"] == pytest.approx(1.0, abs=0.06)
    assert s["closest"] == pytest.approx(1.0)
    assert s["closest_moving"] >= s["closest"]
    assert 1.5 < s["driving_seconds"] < 2.6


def test_legs_and_how_they_ended():
    (leg,) = core.legs(drive())
    assert (leg.places, leg.outcome) == (["area A"], "stopped")
    assert leg.metres == pytest.approx(1.0, abs=0.06)


def test_how_long_stopping_took():
    ((said, took),) = core.stop_reactions(drive())
    assert said == 1.95 and 0.1 < took < 0.6


def test_a_stop_while_standing_is_not_counted():
    run = drive()
    run.stops = [5.0]
    assert core.stop_reactions(run) == []


def test_the_page_escapes_what_was_said_and_the_picture_has_the_path():
    run = drive()
    grid = np.zeros((40, 80), np.int8)
    picture = render.map_picture(grid, 0.05, (-1.0, -1.0), run, width=400)
    assert picture.size == (400, 200)
    assert render.PATH in [c for _, c in picture.getcolors(100000)]
    page = render.page("x<y", run, picture)
    assert "stop &lt;now&gt;" in page and "x&lt;y" in page and "<now>" not in page
    assert isinstance(render.summary_picture(run, picture), Image.Image)


def test_an_empty_run_does_not_fail():
    assert core.summary(core.Run())["closest"] is None
    assert "no person seen" in render.page("empty", core.Run(), None)


def test_a_new_order_ends_the_stretch_before_it():
    run = drive()
    run.status = [
        (0.0, core.EXPLORING, ""),
        (1.0, core.NAVIGATING, "area A"),
        (2.5, core.SUCCEEDED, "area A"),
    ]
    run.orders = [0.9]
    first, second = core.legs(run)
    assert (first.places, first.outcome) == ([], "replaced")
    assert (second.places, second.outcome) == (["area A"], "done")
