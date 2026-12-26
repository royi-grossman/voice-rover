#!/usr/bin/env python3
"""How often "go to area A", B, C and D are understood, many times by every voice.

Piper says a sentence a little differently each time, and evaluate.py has each sentence only once.
Same audio path as there. Needs ``download_models.py --evaluation``.

    python3 area_orders.py --set heldout --repeats 8
"""

from __future__ import annotations

import argparse
from collections import Counter

import numpy as np
import onnxruntime
from evaluate import (
    CLEAN,
    HELDOUT_VOICES,
    VOICES,
    AudioPath,
    Synth,
    machinery_noise,
    mix,
    pink_noise,
    snr_label,
)

from rover_voice import stt
from rover_voice.audio import SAMPLE_RATE
from rover_voice.intent import MOTION, Action

TAUGHT = ("loading bay", "office", "packing area")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--set", default="dev", choices=("dev", "heldout"))
    parser.add_argument("--repeats", type=int, default=2)
    parser.add_argument("--snr", type=float, default=10.0, help="of the noisy half, in dB")
    parser.add_argument("--seed", type=int, default=7)
    args = parser.parse_args()

    onnxruntime.set_seed(args.seed)
    rng = np.random.default_rng(args.seed)
    synth = Synth()
    path = AudioPath(stt.DEFAULT_RECOGNISER, stt.HOTWORD_SCORE)
    clips, right, wrong, misheard = Counter(), Counter(), Counter(), Counter()
    for voice in {"dev": VOICES, "heldout": HELDOUT_VOICES}[args.set]:
        for letter in "ABCD":
            place = f"area {letter}"
            for repeat in range(args.repeats):
                speech = synth.say(f"go to {place.lower()}", voice)
                speech = np.pad(speech, (SAMPLE_RATE // 5, SAMPLE_RATE * 4 // 5))
                noise = (pink_noise, machinery_noise)[repeat % 2](speech.size, rng)
                for snr in (CLEAN, args.snr):
                    audio = speech if snr is CLEAN else mix(speech, noise, snr)
                    heard, intents, _, _ = path.run(audio, TAUGHT)
                    ok = any(i.action is Action.GO_TO and i.place == place for i in intents)
                    bad = any(i.action in MOTION and i.place != place for i in intents)
                    label = voice[0] + ("" if voice[1] is None else f"#{voice[1]}")
                    for key in ("all", snr_label(snr), place, label):
                        clips[key] += 1
                        right[key] += ok
                        wrong[key] += bad
                    if not ok:
                        misheard[f"{place}: {heard}"] += 1

    print("| | Understood | Drives to a wrong place |\n|---|---|---|")
    for key, count in clips.items():
        print(f"| {key} | {right[key]}/{count} | {wrong[key]} |")
    print("\nNot understood:", "; ".join(f"{k} ({n})" for k, n in misheard.most_common()))


if __name__ == "__main__":
    main()
