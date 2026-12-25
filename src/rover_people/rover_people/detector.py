"""People in a camera image: YOLOX (Apache-2.0) with ONNX Runtime on the CPU."""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

PERSON = 0  # in the COCO classes the network was trained on
STRIDES = (8, 16, 32)
PADDING = 114  # the grey of the borders in training
DEFAULT_MODELS_DIR = "/opt/rover/models"


@dataclass(frozen=True)
class Box:
    """Pixels, with the origin in the top left corner of the image."""

    left: float
    top: float
    right: float
    bottom: float
    score: float


def model_path(name: str) -> Path:
    path = Path(os.environ.get("ROVER_MODELS_DIR", DEFAULT_MODELS_DIR)) / "people" / f"{name}.onnx"
    if not path.exists():
        raise FileNotFoundError(f"model not found: {path} (run scripts/download_model.py)")
    return path


def letterbox(image: np.ndarray, height: int, width: int) -> tuple[np.ndarray, float]:
    """The image scaled to fit the network's input, in the top left corner of a grey one."""
    scale = min(height / image.shape[0], width / image.shape[1])
    size = (round(image.shape[1] * scale), round(image.shape[0] * scale))
    padded = np.full((height, width, 3), PADDING, dtype=np.uint8)
    padded[: size[1], : size[0]] = cv2.resize(image, size, interpolation=cv2.INTER_LINEAR)
    return padded, scale


def cells(height: int, width: int) -> tuple[np.ndarray, np.ndarray]:
    """Grid position and stride of every row of the network's output."""
    grids, strides = [], []
    for stride in STRIDES:
        rows, columns = np.mgrid[: height // stride, : width // stride]
        grids.append(np.column_stack([columns.ravel(), rows.ravel()]))
        strides.append(np.full(rows.size, stride))
    return np.concatenate(grids), np.concatenate(strides)[:, None]


def decode(
    output: np.ndarray,
    grid: np.ndarray,
    stride: np.ndarray,
    scale: float,
    min_score: float,
    max_overlap: float,
) -> list[Box]:
    """People in the raw output: rows of x, y, w, h, objectness and one score per class."""
    scores = output[:, 4] * output[:, 5 + PERSON]
    # Only where a person is the likeliest class: racks look a little like everything.
    keep = (scores >= min_score) & (output[:, 5:].argmax(axis=1) == PERSON)
    if not keep.any():
        return []
    rows, scores = output[keep], scores[keep]
    centre = (rows[:, :2] + grid[keep]) * stride[keep] / scale
    size = np.exp(rows[:, 2:4]) * stride[keep] / scale
    corner = centre - size / 2
    chosen = cv2.dnn.NMSBoxes(
        np.hstack([corner, size]).tolist(), scores.tolist(), min_score, max_overlap
    )
    return [
        Box(*corner[i].tolist(), *(corner[i] + size[i]).tolist(), float(scores[i]))
        for i in np.array(chosen, dtype=int).ravel()
    ]


class Detector:
    def __init__(self, path: Path, min_score: float, max_overlap: float = 0.5, threads: int = 1):
        import onnxruntime

        options = onnxruntime.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        # Idle threads must not spin: the simulation needs every core.
        options.add_session_config_entry("session.intra_op.allow_spinning", "0")
        self._session = onnxruntime.InferenceSession(
            str(path), options, providers=["CPUExecutionProvider"]
        )
        source = self._session.get_inputs()[0]
        self._input = source.name
        self._height, self._width = source.shape[2:]
        self._grid, self._stride = cells(self._height, self._width)
        self._min_score = min_score
        self._max_overlap = max_overlap

    def detect(self, bgr: np.ndarray) -> list[Box]:
        padded, scale = letterbox(bgr, self._height, self._width)
        blob = padded.transpose(2, 0, 1)[None].astype(np.float32)
        output = self._session.run(None, {self._input: blob})[0][0]
        return decode(output, self._grid, self._stride, scale, self._min_score, self._max_overlap)
