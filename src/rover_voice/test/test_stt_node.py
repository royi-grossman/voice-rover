"""The stt node against a fake detector and recogniser. Needs a ROS workspace."""

import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("rover_interfaces.msg")

from test_vad import LoudnessScorer, audio  # noqa: E402

from rover_voice.audio import to_pcm  # noqa: E402
from rover_voice.nodes import stt_node  # noqa: E402
from rover_voice.nodes.common import audio_message  # noqa: E402


@pytest.fixture
def node(monkeypatch):
    monkeypatch.setattr(stt_node.models, "recogniser_dir", lambda name: None)
    monkeypatch.setattr(stt_node.models, "vad_model_path", lambda: None)
    monkeypatch.setattr(stt_node.stt, "create", lambda *args: None)
    monkeypatch.setattr(stt_node, "SileroVad", lambda path: LoudnessScorer())
    rclpy.init()
    node = stt_node.SttNode()
    node.submitted = []
    node._submit = node.submitted.extend
    yield node
    node.destroy_node()
    rclpy.shutdown()


def chunk(node, last, *parts):
    return audio_message(node, to_pcm(audio(*parts)), 16_000, last)


def test_a_stream_that_breaks_off_is_discarded_and_not_joined_to_the_next(node):
    node._on_audio(chunk(node, False, (1.0, 0.5)))
    node._last_audio = time.monotonic() - 2 * node._idle_timeout
    node._on_timer()
    assert node.submitted == []

    node._on_audio(chunk(node, True, (0.5, 0.5)))
    ((_, utterance),) = node.submitted
    assert utterance.size < 16_000
