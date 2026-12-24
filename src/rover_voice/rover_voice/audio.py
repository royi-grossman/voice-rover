"""PCM helpers shared by the nodes, the tools and the tests."""

from __future__ import annotations

import wave
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

SAMPLE_RATE = 16_000

Pcm = NDArray[np.int16]
Samples = NDArray[np.float32]


def to_float(pcm: Pcm) -> Samples:
    return pcm.astype(np.float32) / 32768.0


def to_pcm(samples: Samples) -> Pcm:
    return (np.clip(samples, -1.0, 1.0) * 32767.0).astype(np.int16)


def resample(samples: Samples, source_rate: int, target_rate: int = SAMPLE_RATE) -> Samples:
    """Linear resampling with a moving-average anti-alias filter; adequate for speech."""
    if source_rate == target_rate or samples.size == 0:
        return samples.astype(np.float32)
    if source_rate > target_rate:
        width = round(source_rate / target_rate)
        if width > 1:
            samples = np.convolve(samples, np.ones(width) / width, mode="same")
    count = int(samples.size * target_rate / source_rate)
    positions = np.arange(count) * (source_rate / target_rate)
    return np.interp(positions, np.arange(samples.size), samples).astype(np.float32)


def read_wav(path: str | Path) -> tuple[Pcm, int]:
    """Read a 16-bit PCM WAV file, mixing down to mono."""
    with wave.open(str(path), "rb") as wav:
        if wav.getsampwidth() != 2:
            raise ValueError(f"{path}: only 16-bit PCM is supported")
        channels = wav.getnchannels()
        rate = wav.getframerate()
        data = np.frombuffer(wav.readframes(wav.getnframes()), dtype=np.int16)
    if channels > 1:
        data = data.reshape(-1, channels).mean(axis=1).astype(np.int16)
    return data, rate


def write_wav(path: str | Path, pcm: Pcm, rate: int) -> None:
    with wave.open(str(path), "wb") as wav:
        wav.setnchannels(1)
        wav.setsampwidth(2)
        wav.setframerate(rate)
        wav.writeframes(pcm.tobytes())
