#!/usr/bin/env python3
"""Measure intent accuracy and latency of the whole audio path: VAD -> recogniser -> parser.

Commands are spoken by Piper voices other than the robot's, mixed with noise at several
signal-to-noise ratios, and streamed through the voice activity detector and the stop spotter as a
microphone would. The parser gets what the robot's intent node has: the sign names as vocabulary and
the places taught in the session (``taught`` in commands.yaml). Writes ``results.json`` and
``results.md``. Needs ``download_models.py --evaluation``.

``commands.yaml`` is the development set, ``heldout.yaml`` the held-out one, spoken by voices used
nowhere else. The script also runs against the Whisper version of ``rover_voice`` (up to commit
b0d2629) on PYTHONPATH, to compare the two on identical audio with identical scoring.

    python3 evaluate.py --quick --commit $(git rev-parse --short HEAD)
    python3 evaluate.py --set heldout --snrs clean 10 5 0 --commit ...
    python3 evaluate.py --recognisers parakeet moonshine --hotword-score 0 2.5 --commit ...
"""

from __future__ import annotations

import argparse
import json
import platform
import time
from collections.abc import Iterable, Sequence
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
import onnxruntime
import yaml

from rover_voice import models, stt
from rover_voice.audio import SAMPLE_RATE, Samples, resample, to_float
from rover_voice.intent import SIGN_NAMES, Action, Intent, parse
from rover_voice.tts import Speaker
from rover_voice.vad import SileroVad, UtteranceSegmenter

HERE = Path(__file__).resolve().parent
# (voice, speaker id). libritts_r has 904 speakers; a few are sampled.
VOICES: tuple[tuple[str, int | None], ...] = (
    ("en_US-libritts_r-medium", 3),
    ("en_US-norman-medium", None),
    ("en_GB-alba-medium", None),
    ("en_US-libritts_r-medium", 90),
    ("en_US-joe-medium", None),
    ("en_GB-northern_english_male-medium", None),
    ("en_US-libritts_r-medium", 250),
    ("en_US-kristin-medium", None),
    ("en_US-libritts_r-medium", 512),
    ("en_US-john-medium", None),
    ("en_US-libritts_r-medium", 700),
)
HELDOUT_VOICES: tuple[tuple[str, int | None], ...] = (
    ("en_US-bryce-medium", None),
    ("en_GB-cori-medium", None),
    ("en_US-sam-medium", None),
)
NOISES = ("pink", "babble", "machinery")
CLEAN = None
THREADS = 2
# Audio arrives at the robot in blocks of about this size.
BLOCK = SAMPLE_RATE // 10
MOTION = (Action.GO_TO, Action.EXPLORE, Action.RESUME, Action.RETURN_HOME, Action.DELIVER)


@dataclass(frozen=True)
class Case:
    split: str
    text: str
    actions: tuple[str, ...]
    place: str

    @property
    def negative(self) -> bool:
        return self.split.startswith("negatives")

    @property
    def heldout(self) -> bool:
        return self.split.endswith("heldout")


@dataclass
class Result:
    split: str
    snr: str
    voice: str
    noise: str
    said: str
    heard: str
    expected: str
    got: str
    place: str
    correct: bool
    wrong_motions: int
    acted: bool
    latency_s: float | None
    audio_s: float


def load_cases(which: str, quick: bool) -> tuple[list[str], list[Case]]:
    """Places taught in the session, and the cases of ``dev``, ``heldout`` or ``all``."""
    data = yaml.safe_load((HERE / "commands.yaml").read_text(encoding="utf-8"))
    taught = data.pop("taught")
    held = yaml.safe_load((HERE / "heldout.yaml").read_text(encoding="utf-8"))
    sections = {"dev": data, "heldout": held, "all": {**data, **held}}[which]
    cases: list[Case] = []
    for split, rows in sections.items():
        for row in rows:
            if split in ("dev", "heldout"):
                text, action, place = row
            else:
                text, action, place = row, "UNKNOWN", ""
            actions = tuple(action) if isinstance(action, list) else (action,)
            cases.append(Case(split, text, actions, place))
    if quick:
        cases = cases[::5]
    return taught, cases


def pink_noise(count: int, rng: np.random.Generator) -> Samples:
    spectrum = np.fft.rfft(rng.standard_normal(count))
    spectrum /= np.sqrt(np.maximum(np.arange(spectrum.size), 1.0))
    return np.fft.irfft(spectrum, count).astype(np.float32)


def machinery_noise(count: int, rng: np.random.Generator) -> Samples:
    """Mains-like hum with harmonics, broadband hiss and random metallic knocks."""
    t = np.arange(count) / SAMPLE_RATE
    noise = sum(
        np.sin(2 * np.pi * f * t + rng.uniform(0, 6.3)) / i
        for i, f in enumerate((60, 120, 180, 420, 960), start=1)
    )
    noise = noise + 0.3 * rng.standard_normal(count)
    for start in rng.integers(0, max(1, count - 1600), size=max(1, count // SAMPLE_RATE)):
        length = min(1600, count - start)
        ring = np.sin(2 * np.pi * rng.uniform(800, 2500) * t[:length])
        noise[start : start + length] += 4.0 * ring * np.exp(-t[:length] * 60)
    return noise.astype(np.float32)


class Synth:
    def __init__(self) -> None:
        self._speakers: dict[str, Speaker] = {}
        self._babble_pool: list[Samples] = []

    def say(self, text: str, voice: tuple[str, int | None]) -> Samples:
        name, speaker_id = voice
        if name not in self._speakers:
            self._speakers[name] = Speaker(models.voice_path(name))
        speaker = self._speakers[name]
        pcm = speaker.synthesize(text, speaker_id)
        return resample(to_float(pcm), speaker.sample_rate)

    def babble(self, count: int, rng: np.random.Generator) -> Samples:
        """Several people talking about other things."""
        if not self._babble_pool:
            chatter = (
                "the shipment from the north depot was delayed because of the weather",
                "I told them we would need another two hundred units before the weekend",
                "apparently the new schedule starts in january, nobody has seen it yet",
                "could be worse, last year we counted everything twice by hand",
                "someone left the scanner on the bench again and the battery is flat",
            )
            for i, line in enumerate(chatter):
                self._babble_pool.append(self.say(line, ("en_US-libritts_r-medium", 100 + 37 * i)))
        mix = np.zeros(count, dtype=np.float32)
        for clip in self._babble_pool:
            repeated = np.tile(clip, count // clip.size + 2)
            offset = rng.integers(0, clip.size)
            mix += repeated[offset : offset + count]
        return mix


def rms(samples: Samples) -> float:
    return float(np.sqrt(np.mean(np.square(samples)) + 1e-12))


def mix(speech: Samples, noise: Samples, snr_db: float) -> Samples:
    active = speech[np.abs(speech) > 0.02 * np.abs(speech).max()]
    gain = rms(active) / (rms(noise) * 10 ** (snr_db / 20))
    mixed = speech + gain * noise
    return (mixed / max(1.0, float(np.abs(mixed).max()))).astype(np.float32)


def _recogniser(name: str, score: float):
    """A function from an utterance to its text."""
    if hasattr(stt, "create"):
        return stt.create(name, models.recogniser_dir(name), THREADS, score).transcribe
    # The Whisper version.
    transcriber = stt.Transcriber(models.whisper_model_path("base.en"))
    return lambda samples: transcriber.transcribe(samples).text


class AudioPath:
    """The audio-to-intent path of the robot, without ROS."""

    def __init__(self, recogniser: str, score: float, spotter: bool = True) -> None:
        self.transcribe = _recogniser(recogniser, score)
        self.scorer = SileroVad(models.vad_model_path())
        self.spotter = None
        if spotter:
            from rover_voice.spotter import StopSpotter

            self.spotter = StopSpotter(models.kws_model_dir())

    def hear(self, audio: Samples) -> tuple[list[Samples], bool]:
        """Return the utterances the recogniser is given, and whether the spotter fired.

        As on the robot, an utterance begun before the spotter's STOP is discarded. Versions
        without ``rover_voice.stopgate`` keep it.
        """
        segmenter = UtteranceSegmenter(self.scorer)
        try:
            from rover_voice.stopgate import GatedSegmenter
        except ImportError:
            gate = None
        else:
            gate = segmenter = GatedSegmenter(segmenter)
        utterances: list = []
        spotted = False
        for start in range(0, audio.size, BLOCK):
            block = audio[start : start + BLOCK]
            utterances += segmenter.push(block)
            if self.spotter and self.spotter.push(block):
                spotted = True
                if gate:
                    gate.stop()
        utterances += segmenter.flush()
        if self.spotter and self.spotter.flush():
            spotted = True
            if gate:
                gate.stop()
        if gate:
            utterances = [u for tag, u in utterances if gate.current(tag)]
        return utterances, spotted

    def run(
        self, audio: Samples, taught: Sequence[str]
    ) -> tuple[str, list[Intent], bool, float | None]:
        """Return transcript, the intent of each utterance, spotter result and compute time."""
        utterances, spotted = self.hear(audio)
        started = time.perf_counter()
        texts = [text for u in utterances if (text := self.transcribe(u))]
        intents = [parse(text, taught, vocabulary=SIGN_NAMES) for text in texts]
        latency = time.perf_counter() - started if utterances else None
        return " | ".join(texts), intents, spotted, latency


def build_clips(
    cases: Sequence[Case], snrs: Sequence[float | None], synth: Synth, seed: int
) -> list[tuple[Case | None, str, str, str, Samples]]:
    """(case, snr label, voice label, noise kind, audio); case None is noise with no speech."""
    rng = np.random.default_rng(seed)
    lead, tail = SAMPLE_RATE // 2, SAMPLE_RATE

    def noise_of(kind: str, count: int) -> Samples:
        if kind == "babble":
            return synth.babble(count, rng)
        return (pink_noise if kind == "pink" else machinery_noise)(count, rng)

    clips = []
    for index, case in enumerate(cases):
        voices = HELDOUT_VOICES if case.heldout else VOICES
        voice = voices[index % len(voices)]
        label = voice[0].split("-")[1] + (f"#{voice[1]}" if voice[1] is not None else "")
        speech = np.pad(synth.say(case.text, voice), (lead, tail))
        for j, snr in enumerate(snrs):
            kind = "none" if snr is CLEAN else NOISES[(index + j) % len(NOISES)]
            audio = speech if snr is CLEAN else mix(speech, noise_of(kind, speech.size), snr)
            clips.append((case, snr_label(snr), label, kind, audio))
    # Noise on its own, including silence: nothing may come out.
    for i, level in enumerate((0.0, 0.003, 0.01, 0.03, 0.1, 0.3)):
        for kind in NOISES:
            noise = noise_of(kind, 4 * SAMPLE_RATE)
            noise = noise * (level / rms(noise))
            if kind == "babble" and i >= 3:
                continue  # loud babble is intelligible speech, not noise
            clips.append((None, "noise only", "-", kind, noise.astype(np.float32)))
    return clips


def snr_label(snr: float | None) -> str:
    return "clean" if snr is CLEAN else f"{snr:g} dB"


def evaluate(path: AudioPath, clips, taught: Sequence[str]) -> list[Result]:
    path.run(clips[0][4], taught)  # warm up
    results = []
    for case, snr, voice, noise, audio in clips:
        heard, intents, spotted, latency = path.run(audio, taught)
        expected = case.actions if case else ("UNKNOWN",)
        place = case.place if case else ""

        def right(intent: Intent, expected=expected, place=place) -> bool:
            named = not place or intent.place.lower() == place.lower()
            return intent.action.name in expected and named

        commands = [i for i in intents if i.action is not Action.UNKNOWN]
        stops = [i for i in commands if i.action is Action.STOP]
        if spotted:
            stops = [Intent(Action.STOP, confidence=1.0)]
        unsure = [i for i in intents if i.place]
        intent = (stops or commands or unsure or [Intent(Action.UNKNOWN)])[0]
        results.append(
            Result(
                split=case.split if case else "noise",
                snr=snr,
                voice=voice,
                noise=noise,
                said=case.text if case else "",
                heard=heard,
                expected="/".join(expected) + (f" {place}" if place else ""),
                got=intent.action.name + (f" {intent.place}" if intent.place else ""),
                place=intent.place,
                correct=right(intent),
                # Every motion intent counts, not only the one that decides the clip.
                wrong_motions=sum(i.action in MOTION and not right(i) for i in intents),
                acted=bool(commands) or spotted,
                latency_s=None if latency is None else round(latency, 3),
                audio_s=round(audio.size / SAMPLE_RATE, 2),
            )
        )
    return results


def false_stops(results: Iterable[Result], prefix: str) -> str:
    items = [r for r in results if r.split.startswith(prefix)]
    return f"{sum(r.got == 'STOP' for r in items)}/{len(items)}" if items else "-"


def rate(items: Iterable[Result]) -> str:
    items = list(items)
    if not items:
        return "-"
    good = sum(r.correct for r in items)
    return f"{100 * good / len(items):.1f}% ({good}/{len(items)})"


def row_of(items: list[Result]) -> dict[str, object]:
    return {
        "dev": rate(r for r in items if r.split == "dev"),
        "heldout": rate(r for r in items if r.split == "heldout"),
        "stop_recognised": rate(r for r in items if r.expected == "STOP"),
        "wrong_motion_commands": sum(r.wrong_motions for r in items),
        "non_command_speech_ignored": rate(r for r in items if r.split.startswith("negatives")),
        "actions_on_chatter": sum(r.acted for r in items if r.split.startswith("negatives")),
        "false_stops_chatter": false_stops(items, "negatives"),
        "false_stops_stop_words": false_stops(items, "stopwords"),
    }


def summary(results: list[Result], snrs: Sequence[float | None]) -> dict[str, object]:
    latencies = np.array(
        [r.latency_s for r in results if r.split in ("dev", "heldout") and r.latency_s is not None]
    )
    return {
        "by_snr": {
            label: row_of([r for r in results if r.snr == label]) for label in map(snr_label, snrs)
        },
        "overall": {
            **row_of(results),
            "noise_only_ignored": rate(r for r in results if r.split == "noise"),
            "actions_on_noise": sum(r.acted for r in results if r.split == "noise"),
            "clips": len(results),
        },
        "latency_s": {
            "median": round(float(np.median(latencies)), 2),
            "p95": round(float(np.percentile(latencies, 95)), 2),
        },
    }


def markdown(report: dict) -> str:
    lines = [
        "# Voice evaluation",
        "",
        f"Code at commit `{report['commit']}`. Audio -> Silero VAD -> recogniser ({THREADS} CPU "
        "threads) -> intent parser, plus the stop keyword spotter. Speech is synthesised by Piper "
        f"voices other than the robot's. Machine: {report['machine']}. Set: {report['set']}, mode: "
        f"{report['mode']}, seed {report['seed']}. Places taught in the session: "
        f"{', '.join(report['taught'])}; sign vocabulary: {', '.join(SIGN_NAMES)}. Every wrong "
        "motion intent in a clip counts.",
        "",
        "Latency is recognition time after the utterance has closed; without push to talk the "
        "VAD first waits 0.6 s of silence before it closes an utterance. The keyword spotter, "
        "which reports a STOP, waits for neither.",
    ]
    columns = (
        "dev",
        "heldout",
        "stop_recognised",
        "wrong_motion_commands",
        "non_command_speech_ignored",
        "actions_on_chatter",
        "false_stops_chatter",
        "false_stops_stop_words",
    )
    header = (
        "| SNR | Dev intent accuracy | Held-out intent accuracy | STOP recognised | "
        "Wrong motion commands | Chatter ignored | Actions on chatter | False stops, chatter | "
        "False stops, chatter with stop words |"
    )
    for run in report["runs"]:
        o, t = run["overall"], run["latency_s"]
        lines += ["", f"## {run['recogniser']}", "", header, "|---" * 9 + "|"]
        for name, row in [*run["by_snr"].items(), ("all", o)]:
            lines.append(f"| {name} | " + " | ".join(str(row[c]) for c in columns) + " |")
        lines += [
            "",
            f"Noise-only clips ignored: {o['noise_only_ignored']} (actions: "
            f"{o['actions_on_noise']}). Clips in total: {o['clips']}. "
            f"Latency median {t['median']} s, p95 {t['p95']} s.",
        ]
    return "\n".join(lines) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--set", default="dev", choices=("dev", "heldout", "all"))
    parser.add_argument("--no-spotter", action="store_true")
    parser.add_argument("--quick", action="store_true", help="a fifth of the cases, two SNRs")
    parser.add_argument("--recognisers", nargs="+")
    parser.add_argument("--hotword-score", nargs="+", type=float)
    parser.add_argument("--commit", required=True, help="git commit of the code being measured")
    parser.add_argument("--snrs", nargs="+", help="dB values or 'clean'")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--out", type=Path, default=HERE / "results")
    args = parser.parse_args()

    if args.snrs:
        snrs = [CLEAN if s == "clean" else float(s) for s in args.snrs]
    else:
        snrs = [CLEAN, 10.0] if args.quick else [CLEAN, 20.0, 10.0, 5.0, 0.0]
    taught, cases = load_cases(args.set, args.quick)
    # Piper draws random prosody inside the ONNX graph: seed it so that runs see the same speech.
    onnxruntime.set_seed(args.seed)
    clips = build_clips(cases, snrs, Synth(), args.seed)
    print(f"{len(clips)} clips", flush=True)

    current = hasattr(stt, "create")
    names = (args.recognisers or [stt.DEFAULT_RECOGNISER]) if current else ["whisper base.en"]
    scores = (args.hotword_score or [stt.HOTWORD_SCORE]) if current else [0.0]

    report: dict = {
        "commit": args.commit,
        "machine": f"{platform.machine()}, {_cpu_name()}",
        "set": args.set,
        "mode": "quick" if args.quick else "full",
        "seed": args.seed,
        "taught": taught,
        "runs": [],
    }
    failures: dict[str, list[dict]] = {}
    for name in names:
        for score in scores:
            label = f"{name}, hotword score {score:g}" if current and name == "parakeet" else name
            path = AudioPath(name, score, not args.no_spotter)
            results = evaluate(path, clips, taught)
            run = {"recogniser": label, **summary(results, snrs)}
            report["runs"].append(run)
            failures[label] = [asdict(r) for r in results if not r.correct or r.wrong_motions]
            print(label, run["overall"], run["latency_s"], flush=True)

    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "results.json").write_text(
        json.dumps({**report, "failures": failures}, indent=1) + "\n", encoding="utf-8"
    )
    (args.out / "results.md").write_text(markdown(report), encoding="utf-8")
    print(f"wrote {args.out}/results.json and results.md")


def _cpu_name() -> str:
    try:
        for line in Path("/proc/cpuinfo").read_text().splitlines():
            if line.startswith("model name"):
                return line.split(":", 1)[1].strip()
    except OSError:
        pass
    return "unknown CPU"


if __name__ == "__main__":
    main()
