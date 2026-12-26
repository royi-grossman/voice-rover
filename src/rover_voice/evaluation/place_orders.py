#!/usr/bin/env python3
"""How often each place of the halls is understood when a robot is sent there, by every voice.

The recogniser listens out for the names the robot knows in that hall, as on the robot. ``fleet`` is
the large hall with two robots and ten places named by hand (see ``fleet_check``); the order there
is "send a robot to ...". Same audio path as evaluate.py. Needs ``download_models.py --evaluation``.

    python3 place_orders.py --set heldout --repeats 4 --out heard.json
    python3 place_orders.py --rescore heard.json     # the parser only, on what was heard then
"""

from __future__ import annotations

import argparse
import json
import re
from collections import Counter
from pathlib import Path

import numpy as np
import onnxruntime
from evaluate import (
    CLEAN,
    HELDOUT_VOICES,
    THREADS,
    VOICES,
    AudioPath,
    Synth,
    machinery_noise,
    mix,
    pink_noise,
    snr_label,
)

from rover_voice import models, stt
from rover_voice.audio import SAMPLE_RATE
from rover_voice.intent import MOTION, SIGN_NAMES, Action, parse

SMALL = ("charging station", *(f"area {letter}" for letter in "ABCD"), "pick-up table", "home")
LARGE = ("charging station", *(f"area {letter}" for letter in "ABCDEFGH"), "home")
NAMED = (
    *("south gate", "north gate", "lower shelf", "upper shelf", "south corner", "north corner"),
    *("west end", "east end", "west side", "east side"),
)
# (places the robot knows, what else the recogniser listens out for, the order)
HALLS = {
    "small": (SMALL, (), "go to {}"),
    "large": (LARGE, (), "go to {}"),
    "fleet": ((*LARGE, *NAMED), ("robot one", "robot two"), "send a robot to {}"),
}
# The dispatcher of the fleet takes the address off before it parses the rest.
_ADDRESS = re.compile(
    r"^send (?:a|any|one|another) (?:robot|rover) (?=(?:back )?(?:to|home)\b)", re.I
)


def order(form: str, place: str) -> str:
    if place == "home":
        return form.format(place).replace(" to home", " home")
    return form.format(
        place
        if place == "charging station"
        else f"the {place}"
        if place in NAMED or place == "pick-up table"
        else place.lower()
    )


def judge(row: dict) -> dict:
    places = HALLS[row["hall"]][0]
    intents = [parse(_ADDRESS.sub("go ", t), places, vocabulary=SIGN_NAMES) for t in row["heard"]]

    def goal(intent) -> str:
        return "home" if intent.action is Action.RETURN_HOME else intent.place

    moves = [intent for intent in intents if intent.action in MOTION]
    ok = any(goal(i).lower() == row["place"].lower() for i in moves)
    return {**row, "ok": ok, "wrong": any(goal(i).lower() != row["place"].lower() for i in moves)}


def listen(args: argparse.Namespace) -> list[dict]:
    onnxruntime.set_seed(args.seed)
    rng = np.random.default_rng(args.seed)
    synth = Synth()
    path = AudioPath(stt.DEFAULT_RECOGNISER, stt.HOTWORD_SCORE)
    recogniser = stt.create(
        stt.DEFAULT_RECOGNISER,
        models.recogniser_dir(stt.DEFAULT_RECOGNISER),
        THREADS,
        stt.HOTWORD_SCORE,
    )
    known = {word.lower() for word in stt.DOMAIN_WORDS}
    rows = []
    for voice in {"dev": VOICES, "heldout": HELDOUT_VOICES}[args.set]:
        for hall, (places, more, form) in HALLS.items():
            extra = [place for place in places if place.lower() not in known]
            recogniser.vocabulary = (*stt.DOMAIN_WORDS, *more, *extra)
            for place in places:
                for repeat in range(args.repeats):
                    speech = synth.say(order(form, place), voice)
                    speech = np.pad(speech, (SAMPLE_RATE // 5, SAMPLE_RATE * 4 // 5))
                    noise = (pink_noise, machinery_noise)[repeat % 2](speech.size, rng)
                    for snr in (CLEAN, args.snr):
                        audio = speech if snr is CLEAN else mix(speech, noise, snr)
                        utterances, _ = path.hear(audio)
                        texts = [text for u in utterances if (text := recogniser.transcribe(u))]
                        label = voice[0] + ("" if voice[1] is None else f"#{voice[1]}")
                        rows.append(
                            {
                                "hall": hall,
                                "place": place,
                                "voice": label,
                                "snr": snr_label(snr),
                                "heard": texts,
                            }
                        )
    return rows


def report(rows: list[dict]) -> None:
    clips, right, wrong, misheard = Counter(), Counter(), Counter(), Counter()
    for row in rows:
        place = f"{row['hall']}: {row['place']}"
        for key in ("all", row["hall"], row["snr"], row["voice"], place):
            clips[key] += 1
            right[key] += row["ok"]
            wrong[key] += row["wrong"]
        if not row["ok"] or row["wrong"]:
            misheard[f"{place} <- {' | '.join(row['heard'])}"] += 1
    print("| | Understood | Drives to a wrong place |\n|---|---|---|")
    for key, count in clips.items():
        print(f"| {key} | {right[key]}/{count} | {wrong[key]} |")
    print("\nNot understood:")
    for text, count in sorted(misheard.items(), key=lambda item: (item[0].split("<")[0], -item[1])):
        print(f"- {text} ({count})")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--set", default="dev", choices=("dev", "heldout"))
    parser.add_argument("--repeats", type=int, default=2)
    parser.add_argument("--snr", type=float, default=10.0, help="of the noisy half, in dB")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--out", type=Path, help="keep what was heard")
    parser.add_argument("--rescore", type=Path, help="judge what an earlier run heard")
    args = parser.parse_args()
    rows = json.loads(args.rescore.read_text()) if args.rescore else listen(args)
    if args.out:
        args.out.write_text(json.dumps(rows, indent=0) + "\n")
    report([judge(row) for row in rows])


if __name__ == "__main__":
    main()
