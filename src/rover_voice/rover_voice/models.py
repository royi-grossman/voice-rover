"""Where the model files live. They are fetched by ``scripts/download_models.py``."""

from __future__ import annotations

import os
from pathlib import Path

DEFAULT_MODELS_DIR = "/opt/rover/models"
DEFAULT_VOICE = "en_US-ljspeech-medium"
GERMAN_VOICE = "de_DE-thorsten-medium"


def models_dir() -> Path:
    return Path(os.environ.get("ROVER_MODELS_DIR", DEFAULT_MODELS_DIR))


def _require(path: Path) -> Path:
    if not path.exists():
        raise FileNotFoundError(f"model not found: {path} (run scripts/download_models.py)")
    return path


def vad_model_path() -> Path:
    return _require(models_dir() / "silero" / "silero_vad.onnx")


def recogniser_dir(name: str) -> Path:
    return _require(models_dir() / name / "tokens.txt").parent


def kws_model_dir() -> Path:
    return _require(models_dir() / "kws" / "encoder.onnx").parent


def voice_path(name: str) -> Path:
    return _require(models_dir() / "piper" / f"{name}.onnx")
