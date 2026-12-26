"""The model downloads of the image build put up with a busy host."""

import importlib.util
import urllib.error
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[2]
SCRIPTS = (
    "rover_voice/scripts/download_models.py",
    "rover_people/scripts/download_model.py",
)


def load(path: str):
    spec = importlib.util.spec_from_file_location(Path(path).stem, SRC / path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def host(monkeypatch, module, *answers):
    """urlretrieve that fails with each of `answers` in turn, then succeeds."""
    left = list(answers)
    calls = []

    def retrieve(url, target):
        calls.append(url)
        if left:
            raise left.pop(0)

    monkeypatch.setattr(module.urllib.request, "urlretrieve", retrieve)
    return calls


def http(code: int) -> urllib.error.HTTPError:
    return urllib.error.HTTPError("u", code, "no", None, None)


@pytest.mark.parametrize("path", SCRIPTS)
def test_tries_again_with_growing_pauses(path, monkeypatch, tmp_path):
    module = load(path)
    calls = host(monkeypatch, module, http(503), http(429), urllib.error.URLError("reset"))
    waited = []
    module.download("u", tmp_path / "f", sleep=waited.append)
    assert len(calls) == 4
    assert waited == list(module.PAUSES[:3]) and waited == sorted(waited)


@pytest.mark.parametrize("path", SCRIPTS)
def test_gives_up_in_the_end_and_at_once_on_a_missing_file(path, monkeypatch, tmp_path):
    module = load(path)
    calls = host(monkeypatch, module, *[http(503)] * 9)
    with pytest.raises(urllib.error.HTTPError):
        module.download("u", tmp_path / "f", sleep=lambda _: None)
    assert len(calls) == len(module.PAUSES) + 1
    calls = host(monkeypatch, module, http(404))
    with pytest.raises(urllib.error.HTTPError):
        module.download("u", tmp_path / "f", sleep=lambda _: None)
    assert len(calls) == 1
