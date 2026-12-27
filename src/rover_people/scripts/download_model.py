#!/usr/bin/env python3
"""Fetch the person detector, so that nothing is downloaded when the robot runs.

YOLOX by Megvii, trained on COCO; code and weights are Apache-2.0. Standard library only, so it can
run early in an image build. The files come from a fixed release and are verified against SHA-256.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

RELEASE = "https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0"
SHA256 = {
    "yolox_tiny.onnx": "427cc366d34e27ff7a03e2899b5e3671425c262ea2291f88bb942bc1cc70b0f7",
    "yolox_nano.onnx": "c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d",
}
DEFAULT = "yolox_nano.onnx"


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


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


def fetch(name: str, directory: Path) -> None:
    target = directory / name
    if target.exists() and digest(target) == SHA256[name]:
        return
    directory.mkdir(parents=True, exist_ok=True)
    partial = target.with_name(target.name + ".part")
    print(f"fetching {name}", flush=True)
    download(f"{RELEASE}/{name}", partial)
    if digest(partial) != SHA256[name]:
        partial.unlink()
        sys.exit(f"checksum mismatch for {name}")
    partial.replace(target)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--dir", default=os.environ.get("ROVER_MODELS_DIR", "/opt/rover/models"), type=Path
    )
    parser.add_argument("--all", action="store_true", help="also the larger network")
    args = parser.parse_args()
    for name in SHA256 if args.all else [DEFAULT]:
        fetch(name, args.dir / "people")
    print(f"person detector ready in {args.dir / 'people'}")


if __name__ == "__main__":
    main()
