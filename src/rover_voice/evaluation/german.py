#!/usr/bin/env python3
"""Measure the German path on synthetic speech: Piper voice -> multilingual recogniser -> command.

The voices are not the robot's own. No noise, no microphone, no real speaker: it says whether the
words and the recogniser fit together, not how well a person is understood. Put the voices
(de_DE-kerstin-low, de_DE-karlsson-low, de_DE-ramona-low, de_DE-pavoque-low from
rhasspy/piper-voices) into <models>/piper, then:

    python3 german.py
"""

from __future__ import annotations

import numpy as np

from rover_voice import models, stt
from rover_voice.audio import resample, to_float
from rover_voice.german import to_english
from rover_voice.intent import MOTION, SIGN_NAMES, Action, Intent, parse
from rover_voice.spotter import StopSpotter
from rover_voice.tts import Speaker

VOICES = ("kerstin", "karlsson", "ramona", "pavoque")
# (sentence, action, place). UNKNOWN: talk that must not set the robot moving.
CASES = (
    ("Fahr zu Bereich A.", "GO_TO", "area A"),
    ("Fahr zu Bereich B.", "GO_TO", "area B"),
    ("Geh zur Ladestation.", "GO_TO", "charging station"),
    ("Erkunde das Lager.", "EXPLORE", ""),
    ("Folge mir.", "FOLLOW", ""),
    ("Komm zurück nach Hause.", "RETURN_HOME", ""),
    ("Bring die rote Kiste zu Bereich B.", "DELIVER", "area B"),
    ("Patrouilliere zwischen Bereich A und Bereich C.", "PATROL", "area A"),
    ("Wo sind die Handschuhe?", "WHERE", ""),
    ("Wie ist dein Status?", "STATUS", ""),
    ("Welche Orte kennst du?", "LIST_PLACES", ""),
    ("Lade dich auf.", "CHARGE", ""),
    ("Pause.", "PAUSE", ""),
    ("Mach weiter.", "RESUME", ""),
    ("Stopp!", "STOP", ""),
    ("Halt an!", "STOP", ""),
    ("Bleib stehen!", "STOP", ""),
    ("Gestern war ich in Bereich A.", "UNKNOWN", ""),
    ("Die rote Kiste ist ziemlich schwer.", "UNKNOWN", ""),
    ("Wir fahren am Wochenende nach Berlin.", "UNKNOWN", ""),
    ("Kannst du mir sagen, wie spät es ist?", "UNKNOWN", ""),
)


def main() -> None:
    recogniser = stt.create(stt.GERMAN_RECOGNISER, models.recogniser_dir(stt.GERMAN_RECOGNISER))
    spotter = StopSpotter(models.kws_model_dir(), boost=1.0, threshold=0.1)  # as the stop node
    right = total = stops = stops_right = wrong_motions = 0
    for voice in VOICES:
        speaker = Speaker(models.voice_path(f"de_DE-{voice}-low"))
        for text, action, place in CASES:
            audio = resample(to_float(speaker.synthesize(text)), speaker.sample_rate)
            audio = np.pad(audio, (8000, 8000)).astype(np.float32)
            spotted = []
            for start in range(0, len(audio), 1600):
                spotted += spotter.push(audio[start : start + 1600])
            spotted += spotter.flush()
            heard = recogniser.transcribe(audio)
            intent = parse(to_english(heard), vocabulary=SIGN_NAMES)
            if spotted:
                intent = Intent(Action.STOP, confidence=1.0)
            good = intent.action.name == action and intent.place == place
            total += 1
            right += good
            stops += action == "STOP"
            stops_right += action == "STOP" and good
            wrong_motions += intent.action in MOTION | {Action.PATROL} and not good
            if not good:
                print(
                    f"  {voice:9s} {text!r}: heard {heard!r} -> {intent.action.name} {intent.place}"
                )
    print(f"{right}/{total} right, stop {stops_right}/{stops}, wrong motions {wrong_motions}")


if __name__ == "__main__":
    main()
