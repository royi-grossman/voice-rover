import numpy as np
import pytest

pytest.importorskip("gz.transport13")

from rover_benchmark.one_take import mix, real_time_factor  # noqa: E402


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
