#!/usr/bin/env python3
# ruff: noqa: E501  (the checksum table)
"""Fetch every model rover_voice needs, so that nothing is downloaded at run time.

Standard library only, so it can run early in an image build. Revisions are pinned and large files
are verified against SHA-256. Use ``--evaluation`` to also fetch the voices that play the users in
the evaluation and ``--all-whisper`` for the model comparison.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import sys
import tarfile
import urllib.request
from pathlib import Path

HF = "https://huggingface.co"
PIPER_REVISION = "6f75de497640247e030d7607ac2a5fe335b6f8e9"
SILERO_URL = (
    "https://raw.githubusercontent.com/snakers4/silero-vad/v6.2/"
    "src/silero_vad/data/silero_vad.onnx"
)
WHISPER_REVISIONS = {
    "tiny.en": "0d3d19a32d3338f10357c0889762bd8d64bbdeba",
    "base.en": "3d3d5dee26484f91867d81cb899cfcf72b96be6c",
    "small.en": "d1d751a5f8271d482d14ca55d9e2deeebbae577f",
}
WHISPER_FILES = ("config.json", "model.bin", "tokenizer.json", "vocabulary.txt")
ROBOT_VOICE = "en_US-ljspeech-medium"
EVALUATION_VOICES = (
    "en_US-libritts_r-medium",
    "en_US-norman-medium",
    "en_US-joe-medium",
    "en_GB-alba-medium",
    "en_GB-northern_english_male-medium",
    "en_US-kristin-medium",
    "en_US-john-medium",
    "en_US-bryce-medium",
    "en_GB-cori-medium",
    "en_US-sam-medium",
)
KWS_NAME = "sherpa-onnx-kws-zipformer-gigaspeech-3.3M-2024-01-01"
KWS_URL = f"https://github.com/k2-fsa/sherpa-onnx/releases/download/kws-models/{KWS_NAME}.tar.bz2"
SHA256: dict[str, str] = {  # one line per file, however long
    "kws/model.tar.bz2": "f170013b4716e41b62b9bfd809687c207cef798ef9bc6534d524e17af9b6561a",
    "piper/en_GB-alba-medium.onnx": "1f9da809b6da1ef4190bb5dd6cce4f4af803274539e9cf9e0693085150bac3d7",
    "piper/en_GB-northern_english_male-medium.onnx": "41199d55776c142c151e018cf77bea80ca5f01b7b834f81cd781df5b751bf2fb",
    "piper/en_US-joe-medium.onnx": "abf4b998e34045cbd00eaf050de2de620f81ded6eb8b85a24b022a1c2b3f08d2",
    "piper/en_US-john-medium.onnx": "789c6c875726e627ddee93d51d8727859abe9c091c3d141591f4b83c2072e988",
    "piper/en_US-kristin-medium.onnx": "5849957f929cbf720c258f8458692d6103fff2f0e3d3b19c8259474bb06a18d4",
    "piper/en_US-libritts_r-medium.onnx": "10bb85e071d616fcf4071f369f1799d0491492ab3c5d552ec19fb548fac13195",
    "piper/en_US-ljspeech-medium.onnx": "6f52a751e2349abe7a76735eb09dc1875298c77ea2342ffd2fef79ff81b87f22",
    "piper/en_US-norman-medium.onnx": "b9739443232a80a59c7d18810dd856899bf16a7964725f5ab81ea49b1351cb71",
    "silero/silero_vad.onnx": "1a153a22f4509e292a94e67d6f9b85e8deb25b4988682b7e174c65279d8788e3",
    "whisper/base.en/model.bin": "2a166925539a16005f14ff328359f9b9adb9dc4fb631bb3b227526862e93e2ef",
    "whisper/small.en/model.bin": "62b2a45b05ee59acb4a5341b33ee35e041395d378d418a18acfe4c9e768ee37a",
    "whisper/tiny.en/model.bin": "1a5afae06a4db91c975c9a9d78be5cc110ee4ea022ad57d55492e4550e936b2a",
}


def voice_files(voice: str) -> list[tuple[str, str]]:
    language, name, quality = voice.split("-")
    base = (
        f"{HF}/rhasspy/piper-voices/resolve/{PIPER_REVISION}/"
        f"{language.split('_')[0]}/{language}/{name}/{quality}/{voice}"
    )
    return [(f"{base}.onnx{suffix}", f"piper/{voice}.onnx{suffix}") for suffix in ("", ".json")]


def whisper_files(model: str) -> list[tuple[str, str]]:
    base = f"{HF}/Systran/faster-whisper-{model}/resolve/{WHISPER_REVISIONS[model]}"
    return [(f"{base}/{name}", f"whisper/{model}/{name}") for name in WHISPER_FILES]


def digest(path: Path) -> str:
    sha = hashlib.sha256()
    with path.open("rb") as handle:
        while block := handle.read(1 << 20):
            sha.update(block)
    return sha.hexdigest()


def fetch(url: str, target: Path, relative: str) -> None:
    expected = SHA256.get(relative)
    if target.exists() and (expected is None or digest(target) == expected):
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    partial = target.with_name(target.name + ".part")
    print(f"fetching {relative}", flush=True)
    urllib.request.urlretrieve(url, partial)
    if expected and digest(partial) != expected:
        partial.unlink()
        sys.exit(f"checksum mismatch for {relative}")
    partial.replace(target)


def unpack_kws(archive: Path) -> None:
    """Keep the four files the keyword spotter loads, under short names."""
    wanted = {
        f"{KWS_NAME}/{part}-epoch-12-avg-2-chunk-16-left-64.onnx": f"{part}.onnx"
        for part in ("encoder", "decoder", "joiner")
    }
    wanted[f"{KWS_NAME}/tokens.txt"] = "tokens.txt"
    with tarfile.open(archive) as tar:
        for member, name in wanted.items():
            source = tar.extractfile(member)
            if source is None:
                sys.exit(f"{member} is missing from the keyword spotter archive")
            (archive.parent / name).write_bytes(source.read())


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--dir", default=os.environ.get("ROVER_MODELS_DIR", "/opt/rover/models"), type=Path
    )
    parser.add_argument("--whisper", default="base.en", choices=sorted(WHISPER_REVISIONS))
    parser.add_argument("--all-whisper", action="store_true")
    parser.add_argument("--evaluation", action="store_true")
    args = parser.parse_args()

    files = [(SILERO_URL, "silero/silero_vad.onnx"), *voice_files(ROBOT_VOICE)]
    for model in WHISPER_REVISIONS if args.all_whisper else [args.whisper]:
        files += whisper_files(model)
    if args.evaluation:
        for voice in EVALUATION_VOICES:
            files += voice_files(voice)
    for url, relative in files:
        fetch(url, args.dir / relative, relative)
    archive = args.dir / "kws" / "model.tar.bz2"
    fetch(KWS_URL, archive, "kws/model.tar.bz2")
    unpack_kws(archive)
    print(f"models ready in {args.dir}")


if __name__ == "__main__":
    main()
