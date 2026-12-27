import numpy as np
import pytest

from rover_benchmark import smooth


def test_a_straight_line_is_calm():
    line = np.array([[0.0, 0.0], [3.0, 0.0]])
    assert smooth.turning(line) == (0.0, 0.0)
    assert smooth.length(smooth.resample(line)) == pytest.approx(2.9)


def test_a_weaving_line_changes_direction_often():
    x = np.linspace(0, 6, 600)
    changes, degrees = smooth.turning(np.column_stack([x, 0.1 * np.sin(2 * np.pi * x)]))
    assert 1.5 < changes < 2.5 and degrees > 100


def test_an_arc_bends_one_way_only():
    angle = np.linspace(0, np.pi / 2, 200)
    changes, degrees = smooth.turning(2 * np.column_stack([np.cos(angle), np.sin(angle)]))
    assert changes == 0 and degrees == pytest.approx(29, abs=3)


def test_offset_from_a_path_counts_between_the_corners():
    path = np.array([[0.0, 0.0], [2.0, 0.0]])
    assert smooth.offset((1.0, 0.5), path) == pytest.approx(0.5)
    assert smooth.offset((3.0, 0.0), path) == pytest.approx(1.0)
