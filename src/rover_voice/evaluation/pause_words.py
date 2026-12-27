#!/usr/bin/env python3
"""How often "pause" and "stop" are heard, how fast, and how often in talk that is no order.

The recogniser and the stop spotter get the same clips: orders, talk with words that sound like
"pause" ("because"), and talk that contains the word. Needs ``download_models.py --evaluation``.

    python3 pause_words.py --set heldout --repeats 3
    python3 pause_words.py --boost 1.5   # with "pause" as a hotword of that score
"""

from __future__ import annotations

import argparse
import time

import numpy as np
import onnxruntime
from evaluate import (
    BLOCK,
    HELDOUT_VOICES,
    NOISES,
    THREADS,
    VOICES,
    Synth,
    machinery_noise,
    mix,
    pink_noise,
    snr_label,
)

from rover_voice import models, stt
from rover_voice.audio import SAMPLE_RATE
from rover_voice.intent import parse
from rover_voice.spotter import StopSpotter
from rover_voice.vad import SileroVad, UtteranceSegmenter

SNRS = (None, 10.0, 5.0, 0.0)
PAUSE = (
    "pause",
    "Pause!",
    "pause please",
    "robot, pause",
    "please pause",
    "pause the mission",
    "pause for a moment",
)
STOP = (
    "stop",
    "Stop!",
    "halt",
    "freeze",
    "robot, stop",
    "stop right there",
    "please stop",
)
# Not orders. The held-out ones were written together with the others and are never tuned on.
ALIKE = {
    "dev": (
        "Because.",
        "I came late because of the rain.",
        "Because the lift was broken we took the stairs.",
        "That's the cause of it.",
        "The dog has dirty paws.",
        "My boss is on holiday.",
        "Look at the last clause of the contract.",
        "There was a lot of applause.",
        "The house at the corner is for sale.",
        "Of course you can.",
        "Put the parts on the shelf.",
        "It is possible, I suppose.",
    ),
    "heldout": (
        "Because I said so.",
        "They closed early because nobody came.",
        "What caused the delay?",
        "The cat hurt its paw.",
        "Santa Claus came to the office.",
        "He was lost for a while.",
        "The post comes at ten.",
        "Pass me the box, please.",
    ),
}
SAID = {
    "dev": (
        "There was a long pause.",
        "We had to pause production last week.",
        "Did you press the pause button?",
        "Let's take a pause at noon.",
    ),
    "heldout": (
        "After a short pause she went on.",
        "They paused the project in May.",
        "The pause between the shifts is too long.",
        "I never pause the music.",
    ),
}


def clips_of(which: str, repeats: int) -> list[dict]:
    voices = VOICES if which == "dev" else HELDOUT_VOICES
    synth, rng = Synth(), np.random.default_rng(1)
    clips = []
    groups = {"pause": PAUSE, "stop": STOP, "alike": ALIKE[which], "said": SAID[which]}
    for group, texts in groups.items():
        for index, (text, voice, _) in enumerate(
            (t, v, r) for t in texts for v in voices for r in range(repeats)
        ):
            speech = np.pad(synth.say(text, voice), (SAMPLE_RATE // 2, SAMPLE_RATE))
            for j, snr in enumerate(SNRS):
                kind = NOISES[(index + j) % len(NOISES)]
                audio = speech
                if snr is not None:
                    if kind == "babble":
                        noise = synth.babble(speech.size, rng)
                    else:
                        noise = {"pink": pink_noise, "machinery": machinery_noise}[kind](
                            speech.size, rng
                        )
                    audio = mix(speech, noise, snr)
                loud = np.flatnonzero(np.abs(speech) > 0.02 * np.abs(speech).max())
                clips.append(
                    {
                        "group": group,
                        "text": text,
                        "voice": f"{voice[0]}#{voice[1]}",
                        "snr": snr_label(snr),
                        "end": loud[-1] / SAMPLE_RATE,
                        "audio": audio,
                    }
                )
    return clips


def spotted(spotter: StopSpotter, audio) -> list[tuple[str, float]]:
    """The words, and the second of the recording at which each was reported."""
    heard = []
    for start in range(0, audio.size, BLOCK):
        block = audio[start : start + BLOCK]
        heard += [(word, (start + block.size) / SAMPLE_RATE) for word in spotter.push(block)]
    return heard + [(word, audio.size / SAMPLE_RATE) for word in spotter.flush()]


def recognised(scorer, recogniser, audio) -> tuple[str, list[str], float]:
    """Text, actions and the second at which the first was known, computing time included."""
    segmenter, texts, actions, when = UtteranceSegmenter(scorer), [], [], 0.0
    for start in range(0, audio.size + BLOCK, BLOCK):
        done = segmenter.push(audio[start : start + BLOCK]) if start < audio.size else []
        for utterance in done or (segmenter.flush() if start >= audio.size else []):
            began = time.perf_counter()
            texts.append(recogniser.transcribe(utterance))
            took = time.perf_counter() - began
            when = when or min(start + BLOCK, audio.size) / SAMPLE_RATE + took
            actions.append(parse(texts[-1]).action.name)
    return " | ".join(texts), actions, when


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--set", choices=("dev", "heldout"), default="dev")
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--boost", type=float, help='try "pause" as a hotword of this score')
    args = parser.parse_args()
    if args.boost:
        plain = stt.hotwords
        stt.hotwords = lambda words: f"{plain(words)}/pause :{args.boost:g}"
    onnxruntime.set_seed(1)
    recogniser = stt.create(
        stt.DEFAULT_RECOGNISER, models.recogniser_dir(stt.DEFAULT_RECOGNISER), THREADS
    )
    scorer, spotter = SileroVad(models.vad_model_path()), StopSpotter(models.kws_model_dir())
    rows: dict[str, list] = {}
    for clip in clips_of(args.set, args.repeats):
        text, actions, when = recognised(scorer, recogniser, clip["audio"])
        rows.setdefault(clip["group"], []).append(
            (clip, text, actions, when - clip["end"], bool(spotted(spotter, clip["audio"])))
        )
    print("| Clips | PAUSE | STOP, recogniser | STOP, spotter |\n|---|---|---|---|")
    for group, found in rows.items():
        paused, stopped = (sum(a in r[2] for r in found) for a in ("PAUSE", "STOP"))
        print(f"| {group}: {len(found)} | {paused} | {stopped} | {sum(r[4] for r in found)} |")
    late = [r[3] for r in rows["pause"] if "PAUSE" in r[2] and r[0]["text"] in PAUSE[:2]]
    print(f'\n"Pause" alone, from its end: median {np.median(late):.2f} s, ', end="")
    print(f"95th percentile {np.percentile(late, 95):.2f} s")
    for group in ("stop", "alike", "said"):
        for clip, text, actions, *_ in rows[group]:
            if "PAUSE" in actions:
                print(f"- false pause: {clip['text']} ({clip['voice']}, {clip['snr']}) <- {text}")


if __name__ == "__main__":
    main()
