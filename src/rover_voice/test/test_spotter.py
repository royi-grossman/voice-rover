import numpy as np
import onnxruntime
import pytest

from rover_voice import models
from rover_voice.audio import resample, to_float
from rover_voice.spotter import StopSpotter
from rover_voice.tts import Speaker


def test_hears_stop_but_not_other_speech() -> None:
    onnxruntime.set_seed(1)  # Piper draws random prosody inside the graph
    try:
        spotter = StopSpotter(models.kws_model_dir())
        speaker = Speaker(models.voice_path(models.DEFAULT_VOICE))
    except FileNotFoundError:
        pytest.skip("models not downloaded")

    def heard(text: str) -> list[str]:
        audio = resample(to_float(speaker.synthesize(text)), speaker.sample_rate)
        silence = np.zeros(8000, dtype=np.float32)
        return spotter.push(np.concatenate([silence, audio])) + spotter.flush()

    assert heard("Stop.") == ["stop"]
    assert heard("Go to the loading bay.") == []
