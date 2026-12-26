#!/usr/bin/env python3
# ruff: noqa: E501  (the checksum table)
"""Fetch every model rover_voice needs, so that nothing is downloaded at run time.

Standard library only, so it can run early in an image build. Revisions are pinned and large files
are verified against SHA-256. Use ``--evaluation`` to also fetch the voices that play the users in
the evaluation and ``--all-recognisers`` for the alternative to the default recogniser.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import sys
import tarfile
import time
import urllib.error
import urllib.request
from pathlib import Path

HF = "https://huggingface.co"
PIPER_REVISION = "6f75de497640247e030d7607ac2a5fe335b6f8e9"
SILERO_URL = (
    "https://raw.githubusercontent.com/snakers4/silero-vad/v6.2/"
    "src/silero_vad/data/silero_vad.onnx"
)
# Hugging Face repository, revision and files of each recogniser of rover_voice.stt. Not the release
# archives of sherpa-onnx: those get replaced under the same name.
RECOGNISERS = {
    "parakeet": (
        "csukuangfj/sherpa-onnx-nemo-parakeet-tdt-0.6b-v2-int8",
        "c71fb9dd741f3f98f5149db796c59affd29341f3",
        ("encoder.int8.onnx", "decoder.int8.onnx", "joiner.int8.onnx", "tokens.txt", "bpe.vocab"),
    ),
    "moonshine": (
        "csukuangfj2/sherpa-onnx-moonshine-base-en-quantized-2026-02-27",
        "8f4d6c58c03d40bcea40043bb7120a878f2bbef6",
        ("encoder_model.ort", "decoder_model_merged.ort", "tokens.txt", "LICENSE"),
    ),
}
# German, only with --german: a recogniser for 25 languages (CC BY 4.0) and a voice (CC0).
RECOGNISERS["parakeet_v3"] = (
    "csukuangfj/sherpa-onnx-nemo-parakeet-tdt-0.6b-v3-int8",
    "1b9656b62082e659d631466eedad15e7fa75b2e0",
    ("encoder.int8.onnx", "decoder.int8.onnx", "joiner.int8.onnx", "tokens.txt", "bpe.vocab"),
)
GERMAN_VOICE = "de_DE-thorsten-medium"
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
    "moonshine/LICENSE": "6148d7574a6554b7379b633cfd4c4fe5840c3f548d13bc83e00b52dc6fa00abd",
    "moonshine/decoder_model_merged.ort": "d9d7b333af34bc552580576ddcf248a1c6c839e0d3b43b09afb9376ed009899d",
    "moonshine/encoder_model.ort": "7c66495948d0d08ec1af454cd4b5514862ae6511e94712a60e6d83eaec8dc8cf",
    "moonshine/tokens.txt": "2870d843e14c1e187bf1913a521562a63b53933814bd7f2145120468f494a049",
    "parakeet/bpe.vocab": "23286427234a08393da0a6511bbccaf8edab3dc77378279d8b129137a235dbbb",
    "parakeet/decoder.int8.onnx": "4d097bae3bac5c96018d5293ba39f1b657296102b142affda40378f38b020f41",
    "parakeet/encoder.int8.onnx": "928beda4b0aeebed5f577a60d7047a798228073fc3d32782ed3e7526f5760353",
    "parakeet/joiner.int8.onnx": "77a29f3e5ac7d37074e0af465391b80f314015d5b97f0f90c6c7767f1d56f428",
    "parakeet/tokens.txt": "ec182b70dd42113aff6c5372c75cac58c952443eb22322f57bbd7f53977d497d",
    "parakeet_v3/bpe.vocab": "41d5e71b3591642eff088151efd7acd4e750124cc0054c8ba9fa3245187a4804",
    "parakeet_v3/decoder.int8.onnx": "0222a86147299d4dee90edf95b6d13827edb42ad8b7c9cf0b2582f030937c0b5",
    "parakeet_v3/encoder.int8.onnx": "75746d7d8c3c386eb12e4a853f97bc821c577f2635aba078777ed3466c5dfd2f",
    "parakeet_v3/joiner.int8.onnx": "cbd02f3696e9944970111fb439d9c3fd365a80374565f13f2b9c7007d253fc98",
    "parakeet_v3/tokens.txt": "d58544679ea4bc6ac563d1f545eb7d474bd6cfa467f0a6e2c1dc1c7d37e3c35d",
    "piper/de_DE-thorsten-medium.onnx": "fd270eb3d1ebf91d763f8a0f949b1b1bebdfefaea18c3aaf8577dd34536e064f",
    "piper/en_GB-alba-medium.onnx": "1f9da809b6da1ef4190bb5dd6cce4f4af803274539e9cf9e0693085150bac3d7",
    "piper/en_GB-cori-medium.onnx": "2e0a55e140de672aa19b182602b407607bd2e6c35fc6020c0b1516053c02e995",
    "piper/en_GB-northern_english_male-medium.onnx": "41199d55776c142c151e018cf77bea80ca5f01b7b834f81cd781df5b751bf2fb",
    "piper/en_US-joe-medium.onnx": "abf4b998e34045cbd00eaf050de2de620f81ded6eb8b85a24b022a1c2b3f08d2",
    "piper/en_US-john-medium.onnx": "789c6c875726e627ddee93d51d8727859abe9c091c3d141591f4b83c2072e988",
    "piper/en_US-kristin-medium.onnx": "5849957f929cbf720c258f8458692d6103fff2f0e3d3b19c8259474bb06a18d4",
    "piper/en_US-libritts_r-medium.onnx": "10bb85e071d616fcf4071f369f1799d0491492ab3c5d552ec19fb548fac13195",
    "piper/en_US-ljspeech-medium.onnx": "6f52a751e2349abe7a76735eb09dc1875298c77ea2342ffd2fef79ff81b87f22",
    "piper/en_US-norman-medium.onnx": "b9739443232a80a59c7d18810dd856899bf16a7964725f5ab81ea49b1351cb71",
    "silero/silero_vad.onnx": "1a153a22f4509e292a94e67d6f9b85e8deb25b4988682b7e174c65279d8788e3",
}


def voice_files(voice: str) -> list[tuple[str, str]]:
    language, name, quality = voice.split("-")
    base = (
        f"{HF}/rhasspy/piper-voices/resolve/{PIPER_REVISION}/"
        f"{language.split('_')[0]}/{language}/{name}/{quality}/{voice}"
    )
    return [(f"{base}.onnx{suffix}", f"piper/{voice}.onnx{suffix}") for suffix in ("", ".json")]


def digest(path: Path) -> str:
    sha = hashlib.sha256()
    with path.open("rb") as handle:
        while block := handle.read(1 << 20):
            sha.update(block)
    return sha.hexdigest()


# A model host that is busy or briefly down answers with these; asking again later usually works.
BUSY = {408, 425, 429, 500, 502, 503, 504}
PAUSES = (5, 15, 45, 120)  # s before each further try


def download(url: str, target: Path, pauses=PAUSES, sleep=time.sleep) -> None:
    """urlretrieve, tried again after growing pauses when the failure may pass."""
    for attempt in range(len(pauses) + 1):
        try:
            urllib.request.urlretrieve(url, target)
            return
        except OSError as error:  # HTTPError, URLError, a cut connection
            code = getattr(error, "code", None)
            cut = isinstance(error, urllib.error.ContentTooShortError)
            if attempt == len(pauses) or (code is not None and code not in BUSY and not cut):
                raise
            print(f"{error}; trying again in {pauses[attempt]} s", flush=True)
            sleep(pauses[attempt])


def fetch(url: str, target: Path, relative: str) -> None:
    expected = SHA256.get(relative)
    if target.exists() and (expected is None or digest(target) == expected):
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    partial = target.with_name(target.name + ".part")
    print(f"fetching {relative}", flush=True)
    download(url, partial)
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


def recogniser_files(name: str) -> list[tuple[str, str]]:
    repository, revision, files = RECOGNISERS[name]
    base = f"{HF}/{repository}/resolve/{revision}"
    return [(f"{base}/{file}", f"{name}/{file}") for file in files]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--dir", default=os.environ.get("ROVER_MODELS_DIR", "/opt/rover/models"), type=Path
    )
    parser.add_argument("--all-recognisers", action="store_true")
    parser.add_argument("--evaluation", action="store_true")
    parser.add_argument("--german", action="store_true")
    args = parser.parse_args()

    files = [(SILERO_URL, "silero/silero_vad.onnx"), *voice_files(ROBOT_VOICE)]
    if args.evaluation:
        for voice in EVALUATION_VOICES:
            files += voice_files(voice)
    names = ["parakeet", "moonshine"] if args.all_recognisers else ["parakeet"]
    if args.german:
        names.append("parakeet_v3")
        files += voice_files(GERMAN_VOICE)
    for name in names:
        files += recogniser_files(name)
    for url, relative in files:
        fetch(url, args.dir / relative, relative)
    archive = args.dir / "kws" / "model.tar.bz2"
    fetch(KWS_URL, archive, "kws/model.tar.bz2")
    unpack_kws(archive)
    print(f"models ready in {args.dir}")


if __name__ == "__main__":
    main()
