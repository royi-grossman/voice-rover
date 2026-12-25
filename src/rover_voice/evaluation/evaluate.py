#!/usr/bin/env python3
"""Measure intent accuracy and latency of the whole audio path: VAD -> Whisper -> parser.

Commands are spoken by Piper voices other than the robot's, mixed with noise at several
signal-to-noise ratios, and streamed through the voice activity detector as a microphone would.
Writes ``results.json`` and ``results.md``. Needs ``download_models.py --evaluation``.

``commands.yaml`` is the development set, ``heldout.yaml`` the held-out one, spoken by voices used
nowhere else. The script also runs against an older ``rover_voice`` on PYTHONPATH, to compare two
versions on identical audio.

    python3 evaluate.py --quick                       # a minute or two, development set
    python3 evaluate.py --set heldout --snrs clean 10 5 0
    python3 evaluate.py --models tiny.en base.en small.en --bias hotwords prompt none
"""

from __future__ import annotations

import argparse
import inspect
import json
import platform
import time
from collections.abc import Iterable, Sequence
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
import onnxruntime
import yaml

from rover_voice import models
from rover_voice.audio import SAMPLE_RATE, Samples, resample, to_float
from rover_voice.intent import Action, Intent, parse
from rover_voice.stt import SttConfig, Transcriber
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
    false_motion: bool
    latency_s: float
    audio_s: float


def load_cases(which: str, quick: bool) -> tuple[list[str], list[Case]]:
    """Cases of the ``dev`` set, the ``heldout`` set or ``all`` of both."""
    data = yaml.safe_load((HERE / "commands.yaml").read_text(encoding="utf-8"))
    places = data.pop("places")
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
    return places, cases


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


class AudioPath:
    """The audio-to-intent path of the robot, without ROS."""

    def __init__(self, model: str, bias: str, spotter: bool = True) -> None:
        config = SttConfig(bias=bias)
        self.transcriber = Transcriber(models.whisper_model_path(model), config)
        self.scorer = SileroVad(models.vad_model_path())
        self.spotter = None
        if spotter and hasattr(models, "kws_model_dir"):
            from rover_voice.spotter import StopSpotter

            self.spotter = StopSpotter(models.kws_model_dir())

    def run(self, audio: Samples, places: Sequence[str]) -> tuple[str, Intent, float]:
        """Return transcript, intent and compute time spent."""
        segmenter = UtteranceSegmenter(self.scorer)
        step = SAMPLE_RATE // 10
        started = time.perf_counter()
        utterances: list[Samples] = []
        for start in range(0, audio.size, step):
            utterances += segmenter.push(audio[start : start + step])
        utterances += segmenter.flush()
        vad_s = time.perf_counter() - started

        # The spotter is a separate process on the robot: it does not add to Whisper's latency.
        spotted = bool(self.spotter and self.spotter.push(audio) + self.spotter.flush())
        closed = "vocabulary" in inspect.signature(parse).parameters
        texts: list[str] = []
        started_stt = time.perf_counter()
        spotting = started_stt - started - vad_s
        intents: list[Intent] = []
        for utterance in utterances:
            text = self.transcriber.transcribe(utterance).text
            if text:
                texts.append(text)
                options = {"vocabulary": places} if closed else {}
                intents.append(parse(text, **options) if closed else parse(text, places))
        latency = time.perf_counter() - started - spotting
        # VAD work is spread over the stream in real use; charge only one frame of it.
        latency -= vad_s * (1 - 0.032 / max(audio.size / SAMPLE_RATE, 0.032))
        commands = [i for i in intents if i.action is not Action.UNKNOWN]
        stops = [i for i in commands if i.action is Action.STOP]
        if spotted:
            stops = [Intent(Action.STOP, confidence=1.0)]
        unsure = [i for i in intents if i.place]
        intent = (stops or commands or unsure or [Intent(Action.UNKNOWN)])[0]
        return " | ".join(texts), intent, latency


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


def evaluate(path: AudioPath, clips, places: Sequence[str]) -> list[Result]:
    path.run(clips[0][4], places)  # warm up
    results = []
    for case, snr, voice, noise, audio in clips:
        heard, intent, latency = path.run(audio, places)
        expected = case.actions if case else ("UNKNOWN",)
        place = case.place if case else ""
        got = intent.action.name
        correct = got in expected and (not place or intent.place.lower() == place.lower())
        moves = intent.action in (Action.GO_TO, Action.EXPLORE, Action.RESUME, Action.RETURN_HOME)
        results.append(
            Result(
                split=case.split if case else "noise",
                snr=snr,
                voice=voice,
                noise=noise,
                said=case.text if case else "",
                heard=heard,
                expected="/".join(expected) + (f" {place}" if place else ""),
                got=got + (f" {intent.place}" if intent.place else ""),
                place=intent.place,
                correct=correct,
                false_motion=moves and not correct,
                latency_s=round(latency, 3),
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
        "wrong_motion_commands": sum(r.false_motion for r in items),
        "non_command_speech_ignored": rate(r for r in items if r.split.startswith("negatives")),
        "false_stops_chatter": false_stops(items, "negatives"),
        "false_stops_stop_words": false_stops(items, "stopwords"),
    }


def summary(results: list[Result], snrs: Sequence[float | None]) -> dict[str, object]:
    latencies = np.array([r.latency_s for r in results if r.split in ("dev", "heldout")])
    return {
        "by_snr": {
            label: row_of([r for r in results if r.snr == label]) for label in map(snr_label, snrs)
        },
        "overall": {
            **row_of(results),
            "noise_only_ignored": rate(r for r in results if r.split == "noise"),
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
        f"Audio -> Silero VAD -> faster-whisper int8 ({report['cpu_threads']} CPU threads, beam "
        f"{report['beam_size']}) -> intent parser, plus the stop keyword spotter. Speech is "
        f"synthesised by Piper voices other than the robot's. Machine: {report['machine']}. "
        f"Set: {report['set']}, mode: {report['mode']}, seed {report['seed']}.",
        "",
        "Latency is compute time from the end of speech to the command; without push to talk the "
        "VAD also waits 0.6 s of silence before it closes an utterance. The keyword spotter, "
        "which reports a STOP, waits for neither.",
    ]
    columns = (
        "dev",
        "heldout",
        "stop_recognised",
        "wrong_motion_commands",
        "non_command_speech_ignored",
        "false_stops_chatter",
        "false_stops_stop_words",
    )
    header = (
        "| SNR | Dev intent accuracy | Held-out intent accuracy | STOP recognised | "
        "Wrong motion commands | Chatter ignored | False stops, chatter | "
        "False stops, chatter with stop words |"
    )
    for run in report["runs"]:
        o, t = run["overall"], run["latency_s"]
        lines += ["", f"## {run['model']}, bias: {run['bias']}", "", header, "|---" * 8 + "|"]
        for name, row in [*run["by_snr"].items(), ("all", o)]:
            lines.append(f"| {name} | " + " | ".join(str(row[c]) for c in columns) + " |")
        lines += [
            "",
            f"Noise-only clips ignored: {o['noise_only_ignored']}. Clips in total: {o['clips']}. "
            f"Latency median {t['median']} s, p95 {t['p95']} s.",
        ]
    return "\n".join(lines) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--set", default="dev", choices=("dev", "heldout", "all"))
    parser.add_argument("--no-spotter", action="store_true")
    parser.add_argument("--quick", action="store_true", help="a fifth of the cases, two SNRs")
    parser.add_argument("--models", nargs="+", default=[models.DEFAULT_WHISPER_MODEL])
    parser.add_argument("--bias", nargs="+", default=[SttConfig.bias])
    parser.add_argument("--snrs", nargs="+", help="dB values or 'clean'")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--out", type=Path, default=HERE / "results")
    args = parser.parse_args()

    if args.snrs:
        snrs = [CLEAN if s == "clean" else float(s) for s in args.snrs]
    else:
        snrs = [CLEAN, 10.0] if args.quick else [CLEAN, 20.0, 10.0, 5.0, 0.0]
    places, cases = load_cases(args.set, args.quick)
    # Piper draws random prosody inside the ONNX graph: seed it so that runs see the same speech.
    onnxruntime.set_seed(args.seed)
    clips = build_clips(cases, snrs, Synth(), args.seed)
    print(f"{len(clips)} clips", flush=True)

    report: dict = {
        "machine": f"{platform.machine()}, {_cpu_name()}",
        "set": args.set,
        "mode": "quick" if args.quick else "full",
        "seed": args.seed,
        "cpu_threads": SttConfig.cpu_threads,
        "beam_size": SttConfig.beam_size,
        "runs": [],
    }
    failures: dict[str, list[dict]] = {}
    for model in args.models:
        for bias in args.bias:
            results = evaluate(AudioPath(model, bias, not args.no_spotter), clips, places)
            run = {"model": model, "bias": bias, **summary(results, snrs)}
            report["runs"].append(run)
            failures[f"{model}/{bias}"] = [asdict(r) for r in results if not r.correct]
            print(model, bias, run["overall"], run["latency_s"], flush=True)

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
