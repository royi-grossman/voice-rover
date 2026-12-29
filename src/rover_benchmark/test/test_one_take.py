import numpy as np
import pytest

pytest.importorskip("gz.transport13")

from rover_benchmark.one_take import handling, mix, real_time_factor  # noqa: E402


def test_speech_lands_at_its_simulated_time():
    voice = np.full(100, 1000, dtype=np.int16)
    track = mix([(1.0, voice, 100), (1.5, voice, 200)], 3.0, 100)
    assert len(track) == 301
    assert track[99] == 0 and track[100] == 1000
    assert track[160] == 2000  # two voices at once are both heard
    assert track[200] == 0 and track[-1] == 0


def test_speech_after_the_end_is_dropped():
    assert not mix([(5.0, np.full(10, 9, dtype=np.int16), 100)], 1.0, 100).any()


def test_real_time_factor():
    assert real_time_factor([(10.0, 100.0), (11.0, 104.0)]) == pytest.approx(0.25)
    assert real_time_factor([(10.0, 100.0)]) == 0.0


def test_when_the_box_was_lifted_and_put_down():
    heights = [(1.0, 0.4), (2.0, 0.41), (3.0, 0.5), (4.0, 0.2), (5.0, 0.005), (6.0, 0.004)]
    assert handling(heights) == {"lifted": 3.0, "put_down": 5.0}
    assert handling(heights[:4]) == {"lifted": 3.0}
    assert handling([]) == {}
