from types import SimpleNamespace

import numpy as np
import pytest

from rover_voice import models
from rover_voice.stt import SherpaRecogniser, create, hotwords


class FakeEngine:
    def __init__(self, text: str) -> None:
        self.text = text
        self.hotwords: list[str | None] = []

    def create_stream(self, hotwords: str | None = None) -> SimpleNamespace:
        self.hotwords.append(hotwords)
        result = SimpleNamespace(text=self.text)
        return SimpleNamespace(accept_waveform=lambda rate, samples: None, result=result)

    def decode_stream(self, stream: SimpleNamespace) -> None:
        pass


AUDIO = np.zeros(16_000, dtype=np.float32)


def test_hotwords_are_listed_in_both_cases_once() -> None:
    assert hotwords(("area B", "Office", "area B")) == "area B/Area B/Office"


def test_a_name_the_model_cannot_spell_does_not_disable_the_others() -> None:
    assert hotwords(("kitchen ☃", "a/b", "dock 2")) == "dock 2/Dock 2"


def test_the_vocabulary_is_read_at_every_utterance() -> None:
    engine = FakeEngine(" Go to Area B. ")
    recogniser = SherpaRecogniser(engine, biased=True)
    recogniser.vocabulary = ("coffee corner",)
    assert recogniser.transcribe(AUDIO) == "Go to Area B."
    assert engine.hotwords == ["go to/Go to/coffee corner/Coffee corner"]


def test_a_model_without_bias_gets_no_hotwords() -> None:
    engine = FakeEngine(" ... ")
    assert SherpaRecogniser(engine, biased=False).transcribe(AUDIO) == ""
    assert engine.hotwords == [None]


def test_an_unknown_recogniser_is_refused() -> None:
    with pytest.raises(ValueError, match="choose from parakeet"):
        create("whisper", ".")


def test_the_real_model_accepts_hotwords() -> None:
    try:
        model = models.recogniser_dir("parakeet")
    except FileNotFoundError:
        pytest.skip("run scripts/download_models.py")
    assert create("parakeet", model).transcribe(AUDIO) == ""
