import math

import numpy as np
import pytest

from rover_calibration import core

RNG = np.random.default_rng(1)


def scan_from(pose, noise=0.01):
    """A lidar in a 6 x 4 m room with a pillar, at `pose`."""
    walls = []
    for x in np.arange(-3, 3, 0.02):
        walls += [(x, -2.0), (x, 2.0)]
    for y in np.arange(-2, 2, 0.02):
        walls += [(-3.0, y), (3.0, y)]
    for a in np.arange(0, math.tau, 0.15):
        walls.append((1.2 + 0.3 * math.cos(a), 0.6 + 0.3 * math.sin(a)))
    world = np.array(walls)
    seen = core.transform(world, core.between(pose, (0.0, 0.0, 0.0)))
    # one return per degree, the nearest
    angle = np.floor(np.degrees(np.arctan2(seen[:, 1], seen[:, 0]))).astype(int)
    distance = np.hypot(*seen.T)
    order = np.lexsort((distance, angle))
    first = order[np.unique(angle[order], return_index=True)[1]]
    return seen[first] + RNG.normal(0, noise, (len(first), 2))


@pytest.mark.parametrize("motion", [(1.0, 0.0, 0.0), (0.02, -0.01, math.pi / 2), (0.9, 0.1, -0.2)])
def test_scan_matching_finds_the_motion(motion):
    start = (-0.5, -0.3, 0.4)
    end = core.compose(start, motion)
    guess = (motion[0] * 1.03, motion[1], motion[2] * 0.96)
    found = core.match(scan_from(start), scan_from(end), guess)
    assert math.dist(found[:2], motion[:2]) < 0.02
    assert abs(core.wrap(found[2] - motion[2])) < math.radians(0.6)


def test_a_turn_far_from_what_the_wheels_said_is_still_found():
    start = (-0.5, -0.3, 0.4)
    end = core.compose(start, (0.0, 0.0, math.radians(105)))
    found = core.match(scan_from(start), scan_from(end), (0.0, 0.0, math.radians(92)))
    assert abs(core.wrap(found[2] - math.radians(105))) < math.radians(0.6)
    assert math.hypot(*found[:2]) < 0.02


def test_the_errors_and_the_wheel_sizes_they_mean():
    legs = [core.Stretch((1.02, 0.0, 0.0), (1.0, 0.0, 0.0)) for _ in range(4)]
    turns = [core.Stretch((0.0, 0.0, 0.97 * 1.5), (0.0, 0.0, 1.5)) for _ in range(4)]
    errors = core.fit(legs + turns)
    assert errors.distance == pytest.approx(1.02)
    assert errors.turn == pytest.approx(0.97)
    assert errors.drift == pytest.approx(0.0)
    proposed = core.proposal(errors, 0.075, 0.37)
    assert proposed["wheel_radius"] == pytest.approx(0.075 / 1.02)
    assert proposed["wheel_separation"] == pytest.approx(0.37 * 0.97 / 1.02)


def test_correcting_the_samples_brings_the_end_home():
    samples = [(0.1, 0.25 * 1.02, 0.0)] * 40 + [(0.1, 0.0, 0.5 * 0.97)] * 31
    assert core.replay(samples, 1.02, 0.97)[0] == pytest.approx(1.0)
    assert core.replay(samples, 1.02, 0.97)[2] == pytest.approx(1.55)
