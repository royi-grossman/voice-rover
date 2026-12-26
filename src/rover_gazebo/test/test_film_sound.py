"""The motor sound follows the joints and nothing else."""

import json

import numpy as np

from rover_gazebo import film_sound


def pitch(sound):
    spectrum = np.abs(np.fft.rfft(sound * np.hanning(len(sound))))
    return np.argmax(spectrum) * film_sound.RATE / len(sound)


def test_silent_while_nothing_moves():
    times = [0.0, 1.0]
    speeds = {name: [0.0, 0.0] for name in film_sound.MOTORS}
    assert np.abs(film_sound.synthesise(times, speeds, 0.0, 1.0)).max() == 0.0


def test_faster_is_higher_and_louder():
    times, elbow = [0.0, 10.0], film_sound.MOTORS["arm_elbow_joint"]
    slow, fast = (
        film_sound.synthesise(times, {"arm_elbow_joint": [v, v]}, 0.0, 0.5)
        for v in (0.1 * elbow.full, elbow.full)
    )
    assert abs(pitch(fast) - elbow.high) < 5
    assert pitch(slow) < pitch(fast) / 2
    assert slow.std() < fast.std() and np.abs(fast).max() <= 1.0


def test_a_recording_that_was_cut_off_still_loads(tmp_path):
    path = tmp_path / "joints.jsonl"
    lines = [{"t": 1.0, "speeds": {"arm_pan_joint": 0.5}},
             {"t": 1.1, "speeds": {"left_wheel_joint": 2.0}}]  # fmt: skip
    path.write_text("\n".join(json.dumps(line) for line in lines) + '\n{"t": 1.2, "spe')
    times, speeds = film_sound.load(path)
    assert times == [1.0, 1.1]
    assert speeds == {"arm_pan_joint": [0.5, 0.5], "left_wheel_joint": [0.0, 2.0]}
