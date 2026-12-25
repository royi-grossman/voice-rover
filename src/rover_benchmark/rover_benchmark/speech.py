"""The user's side of a spoken conversation: synthesised sentences sent as microphone audio.

The user speaks with a Piper voice other than the robot's. It is fetched once, with the pinned
revision and checksum of rover_voice's download script.
"""

import importlib.util
import sys
from pathlib import Path

import numpy as np

# Chosen from the voices of the rover_voice evaluation by what a recogniser the robot does not use
# (Whisper small.en) understands: some voices garble single words such as "stop".
VOICES = ("en_GB-cori-medium", "en_US-joe-medium", "en_GB-alba-medium")
CHUNK_S = 0.1
SILENCE_S = 0.8  # after the sentence, as when a push-to-talk key is released late


def fetch_voice(voice: str, script: Path, directory: Path) -> Path:
    spec = importlib.util.spec_from_file_location("download_models", script)
    download = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = download
    spec.loader.exec_module(download)
    for url, relative in download.voice_files(voice):
        download.fetch(url, directory / relative, relative)
    return directory / "piper" / f"{voice}.onnx"


class User:
    def __init__(self, voice: str, script: Path, directory: Path):
        from rover_voice.tts import Speaker

        self.voice = voice
        self.speaker = Speaker(fetch_voice(voice, script, directory))

    def chunks(self, text: str) -> tuple[list[np.ndarray], int]:
        """The sentence followed by silence, cut as a microphone would deliver it."""
        rate = self.speaker.sample_rate
        silence = np.zeros(int(rate * SILENCE_S), dtype=np.int16)
        pcm = np.concatenate([silence[: rate // 5], self.speaker.synthesize(text), silence])
        step = round(rate * CHUNK_S)
        return [pcm[i : i + step] for i in range(0, len(pcm), step)], rate
