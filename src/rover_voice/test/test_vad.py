import numpy as np
import pytest

from rover_voice import models
from rover_voice.audio import SAMPLE_RATE, resample
from rover_voice.vad import FRAME_SAMPLES, SileroVad, UtteranceSegmenter, VadConfig


class LoudnessScorer:
    """Calls a frame speech when it is loud."""

    def __init__(self) -> None:
        self.resets = 0

    def __call__(self, frame: np.ndarray) -> float:
        return 1.0 if np.abs(frame).mean() > 0.1 else 0.0

    def reset(self) -> None:
        self.resets += 1


def audio(*parts: tuple[float, float]) -> np.ndarray:
    """Concatenate (seconds, amplitude) stretches."""
    return np.concatenate(
        [np.full(int(s * SAMPLE_RATE), level, dtype=np.float32) for s, level in parts]
    )


def feed(segmenter: UtteranceSegmenter, signal: np.ndarray, step: int = 1600) -> list[np.ndarray]:
    out: list[np.ndarray] = []
    for start in range(0, signal.size, step):
        out += segmenter.push(signal[start : start + step])
    return out


@pytest.mark.parametrize("step", [100, FRAME_SAMPLES, 1600, 100_000])
def test_one_utterance_whatever_the_block_size(step: int) -> None:
    segmenter = UtteranceSegmenter(LoudnessScorer())
    found = feed(segmenter, audio((1, 0), (1, 0.5), (1.5, 0)), step)
    assert len(found) == 1
    # Speech plus pre-roll and the closing silence.
    assert 1.8 < found[0].size / SAMPLE_RATE < 2.1
    assert not segmenter.active


def test_pause_between_sentences_splits_them() -> None:
    segmenter = UtteranceSegmenter(LoudnessScorer())
    signal = audio((0.5, 0), (0.5, 0.5), (1, 0), (0.5, 0.5), (1, 0))
    assert len(feed(segmenter, signal)) == 2


def test_short_click_is_ignored() -> None:
    segmenter = UtteranceSegmenter(LoudnessScorer())
    assert feed(segmenter, audio((0.5, 0), (0.05, 0.5), (1, 0))) == []


def test_flush_ends_push_to_talk() -> None:
    scorer = LoudnessScorer()
    segmenter = UtteranceSegmenter(scorer)
    assert feed(segmenter, audio((0.2, 0), (0.6, 0.5))) == []
    assert segmenter.active
    assert len(segmenter.flush()) == 1
    assert not segmenter.active
    assert scorer.resets == 1
    assert segmenter.flush() == []


def test_long_speech_is_cut() -> None:
    segmenter = UtteranceSegmenter(LoudnessScorer(), VadConfig(max_utterance_s=1.0))
    found = feed(segmenter, audio((3.5, 0.5)))
    assert len(found) == 3
    assert all(u.size <= SAMPLE_RATE for u in found)


def test_resample_halves_the_length() -> None:
    assert resample(np.ones(32_000, dtype=np.float32), 32_000).size == 16_000


def test_silero_ignores_silence_and_noise() -> None:
    try:
        path = models.vad_model_path()
    except FileNotFoundError:
        pytest.skip("Silero model not downloaded")
    segmenter = UtteranceSegmenter(SileroVad(path))
    noise = 0.05 * np.random.default_rng(0).standard_normal(2 * SAMPLE_RATE).astype(np.float32)
    signal = np.concatenate([audio((1, 0)), noise])
    assert feed(segmenter, signal) + segmenter.flush() == []
