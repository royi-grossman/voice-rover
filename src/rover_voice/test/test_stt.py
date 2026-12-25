from dataclasses import dataclass
from typing import Any

import numpy as np
import pytest

from rover_voice.stt import SttConfig, Transcriber, filter_segments, rival_area


@dataclass
class Seg:
    text: str
    avg_logprob: float = -0.2
    no_speech_prob: float = 0.05
    compression_ratio: float = 1.0
    start: float = 0.0
    end: float = 1.0


def test_good_segments_are_joined() -> None:
    result = filter_segments([Seg(" Go to "), Seg("area A.")], SttConfig())
    assert result.text == "Go to area A."
    assert 0.8 < result.confidence < 0.83


@pytest.mark.parametrize(
    "segment",
    [
        Seg("go to area A", avg_logprob=-1.1, no_speech_prob=0.9),
        Seg("go to area A", avg_logprob=-1.6),
        Seg("area A area A area A", compression_ratio=3.0),
        Seg(" ... "),
    ],
)
def test_hallucinations_are_dropped(segment: Seg) -> None:
    assert filter_segments([segment], SttConfig()).text == ""


def test_the_bias_list_read_back_is_dropped() -> None:
    echo = Seg("A, area B, area D, loading bay, office.")
    assert filter_segments([echo], SttConfig(), ("area B", "area D", "office")).text == ""
    two = Seg("Don't go to area B, go to the office.")
    assert filter_segments([two], SttConfig(), ("area B", "area D", "office")).text


class FakeModel:
    def __init__(self) -> None:
        self.options: dict[str, Any] = {}

    def transcribe(self, samples: np.ndarray, **options: Any) -> tuple[list[Seg], None]:
        self.options = options
        return [Seg("stop")], None


@pytest.mark.parametrize(
    ("bias", "key"), [("hotwords", "hotwords"), ("prompt", "initial_prompt"), ("none", None)]
)
def test_bias_follows_the_vocabulary(bias: str, key: str | None) -> None:
    model = FakeModel()
    transcriber = Transcriber("unused", SttConfig(bias=bias), model=model)
    transcriber.vocabulary = ("coffee corner",)
    assert transcriber.transcribe(np.zeros(16_000, dtype=np.float32)).text == "stop"
    assert model.options["language"] == "en"
    if key:
        assert "coffee corner" in model.options[key]
    else:
        assert not {"hotwords", "initial_prompt"} & model.options.keys()


@pytest.mark.parametrize(
    ("hypotheses", "rival"),
    [
        ([("Go to area B.", -0.20), ("Go to area D.", -0.35)], "area D"),
        ([("Go to area B.", -0.20), ("Go to area D.", -1.50)], ""),
        ([("Go to area B.", -0.20), ("go to area bee", -0.21)], ""),
        ([], ""),
    ],
)
def test_rival_area(hypotheses: list[tuple[str, float]], rival: str) -> None:
    assert rival_area("Go to area B.", hypotheses, margin=0.5) == rival


def test_an_area_that_was_also_said_is_not_a_rival() -> None:
    text = "don't go to area A, go to area C"
    hypotheses = [(text, -0.2), ("go to area A", -0.3)]
    assert rival_area(text, hypotheses, margin=0.5) == ""


def test_only_lettered_destinations_are_questioned() -> None:
    assert rival_area("go to the office", [("go to area D", -0.1)], margin=0.5) == ""
