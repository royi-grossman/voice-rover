import numpy as np
from test_vad import LoudnessScorer, audio

from rover_voice.intent import Action
from rover_voice.stopgate import GatedSegmenter, StopGuard
from rover_voice.vad import UtteranceSegmenter

SPEECH, QUIET = (1.0, 0.5), (1.0, 0.0)


def gated() -> GatedSegmenter:
    return GatedSegmenter(UtteranceSegmenter(LoudnessScorer()))


def test_an_utterance_waiting_for_the_recogniser_is_dropped_by_a_stop() -> None:
    gate = gated()
    ((tag, _),) = gate.push(audio(SPEECH, QUIET))
    assert gate.current(tag)
    gate.stop()
    assert not gate.current(tag)


def test_a_sentence_still_being_spoken_at_the_stop_is_dropped_too() -> None:
    gate = gated()
    assert gate.push(audio(SPEECH)) == []
    gate.stop()
    ((tag, _),) = gate.push(audio(SPEECH, QUIET))
    assert not gate.current(tag)


def test_what_is_said_after_the_stop_is_kept() -> None:
    gate = gated()
    gate.push(audio(SPEECH, QUIET))
    gate.stop()
    ((tag, _),) = gate.push(audio(SPEECH, QUIET))
    assert gate.current(tag)
    gate.stop()
    gate.push(audio(SPEECH))
    ((tag, _),) = gate.flush()
    assert gate.current(tag)


def test_two_utterances_in_one_block_are_tagged_separately() -> None:
    gate = gated()
    gate.push(audio(SPEECH))
    gate.stop()
    first, second = gate.push(np.concatenate([audio(QUIET), audio(SPEECH, QUIET)]))
    assert not gate.current(first[0])
    assert gate.current(second[0])


def test_a_transcript_crossing_the_stop_cannot_move_the_robot() -> None:
    now = [10.0]
    guard = StopGuard(clock=lambda: now[0])
    assert not guard.blocks(Action.GO_TO)
    guard.stop()
    now[0] += 0.1
    assert guard.blocks(Action.GO_TO)
    assert guard.blocks(Action.RESUME)
    assert guard.blocks(Action.PATROL)
    assert not guard.blocks(Action.STOP)
    assert not guard.blocks(Action.STATUS)
    now[0] += 1.0
    assert not guard.blocks(Action.GO_TO)
