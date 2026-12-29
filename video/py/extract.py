"""Turns one recorded run (rosbag mcap + film_record log) into everything the film needs.

    python py/extract.py <runDir>

Reads <runDir>/run.mcap (a file, or the directory `ros2 bag record` made), state.jsonl and, if
present, report.json. Writes <runDir>/derived/: events.json, console.jsonl (the messages the console
subscribes to, as rosbridge sends them), speech/*.wav and robot/*.jpg.
"""

import argparse
import array
import base64
import bisect
import json
import math
import wave
from pathlib import Path

import yaml
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

# Topics fed to the console, exactly those it subscribes to.
CONSOLE_TOPICS = (
    "/map", "/map_updates", "/tf", "/tf_static", "/scan", "/plan", "/places",
    "/camera/image_raw/compressed", "/voice/transcript", "/voice/command", "/voice/say",
    "/mission/status",
)  # fmt: skip
REQUIRED = (
    "/clock", "/tf", "/tf_static", "/map", "/places", "/mission/status", "/voice/audio_in",
    "/voice/audio_out", "/voice/command", "/voice/say", "/odometry/filtered",
    "/camera/image_raw/compressed",
)  # fmt: skip

GO_TO, STOP, RETURN_HOME = 1, 3, 9
EXPLORING, SUCCEEDED = 2, 4
# "Stop" is caught by the keyword spotter, which writes no words.
SPOTTED = {"<stop keyword>": "Stop"}
STILL = 0.03  # same threshold as rover_benchmark's scenario
LOUD = 600  # int16 amplitude that counts as speech


def plain(value):
    """A decoded ROS message as rosbridge would encode it."""
    if isinstance(value, bool | int | str) or value is None:
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, bytes | bytearray):
        return base64.b64encode(value).decode()
    if isinstance(value, list | tuple | array.array):
        return [plain(v) for v in value]
    names = getattr(value, "__slots__", None) or vars(value)
    return {n: plain(getattr(value, n)) for n in names if not n.startswith("_")}


def bag_files(path: Path) -> list[Path]:
    if path.is_dir():
        return sorted(path.glob("*.mcap"))
    return [path]


def read_bag(path: Path):
    """All messages as (log_time_s, topic, message), in time order."""
    out = []
    for file in bag_files(path):
        with file.open("rb") as stream:
            reader = make_reader(stream, decoder_factories=[DecoderFactory()])
            for _, channel, message, decoded in reader.iter_decoded_messages():
                out.append((message.log_time * 1e-9, channel.topic, decoded))
    out.sort(key=lambda item: item[0])
    return out


class SimClock:
    """Maps the bag's log time to simulated time through /clock (identity with --use-sim-time)."""

    def __init__(self, samples: list[tuple[float, float]]):
        if not samples:
            raise SystemExit("the bag has no /clock: cannot map to simulated time")
        self.log = [s[0] for s in samples]
        self.sim = [s[1] for s in samples]

    def __call__(self, t: float) -> float:
        i = bisect.bisect_right(self.log, t)
        if i == 0:
            return self.sim[0]
        if i == len(self.log):
            return self.sim[-1]
        t0, t1 = self.log[i - 1], self.log[i]
        k = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return self.sim[i - 1] + (self.sim[i] - self.sim[i - 1]) * k


def group_audio(chunks: list[tuple[float, object]]) -> list[dict]:
    """Joins AudioChunk messages into utterances, closed by the `last` flag."""
    utterances, parts = [], []
    for t, msg in chunks:
        parts.append((t, array.array("h", msg.samples), msg.sample_rate))
        if msg.last:
            utterances.append(_utterance(parts))
            parts = []
    if parts:
        utterances.append(_utterance(parts))
    return utterances


def _utterance(parts) -> dict:
    pcm = array.array("h")
    for _, samples, _ in parts:
        pcm.extend(samples)
    return {"parts": parts, "pcm": pcm, "rate": parts[0][2]}


def speech_bounds(utterance: dict) -> dict:
    """When the first and last audible samples were spoken, in sim time and in the wav.

    Operator audio is paced like a microphone, so a chunk's time is when its first sample was
    spoken. Below real time factor 1 one second of audio covers less than a second of sim time.
    """
    parts, rate, pcm = utterance["parts"], utterance["rate"], utterance["pcm"]
    loud = [i for i, v in enumerate(pcm) if abs(v) > LOUD]
    first, last = (loud[0], loud[-1]) if loud else (0, max(len(pcm) - 1, 0))
    paces = [
        (parts[i + 1][0] - parts[i][0]) / (len(parts[i][1]) / rate)
        for i in range(len(parts) - 1)
        if parts[i][1]
    ]
    pace = sorted(paces)[len(paces) // 2] if paces else 1.0

    def at(sample: int) -> float:
        offset = 0
        for t, samples, _ in parts:
            if sample < offset + len(samples):
                return t + (sample - offset) / rate * pace
            offset += len(samples)
        return parts[-1][0]

    return {
        "start": at(first),
        "end": at(last),
        "wav_start_s": first / rate,
        "wav_end_s": (last + 1) / rate,
    }


def path_length(points: list[tuple[float, float]]) -> float:
    return sum(math.dist(a, b) for a, b in zip(points, points[1:], strict=False))


def stop_time(odometry: list[tuple[float, float, float]], after: float) -> float | None:
    """First time after `after` from which the robot stays still for half a second."""
    start = None
    for t, speed, turn in odometry:
        if t < after:
            continue
        if speed < STILL and turn < STILL:
            start = t if start is None else start
            if t - start >= 0.5:
                return start
        else:
            start = None
    return start


def low_obstacle_pass(frames: list[dict], layout: dict) -> dict | None:
    """The closest the moving robot came to a pallet, which lies below the lidar's scan plane."""
    best = None
    for before, frame in zip(frames, frames[5:], strict=False):
        x, y, _, _ = frame["poses"]["rover"]
        if math.dist((x, y), before["poses"]["rover"][:2]) < 0.03:
            continue
        for box in layout.get("low_obstacles", []):
            if not box["name"].startswith("pallet"):
                continue  # the film names what it shows
            bx, by, byaw = box["pose"]
            c, s = math.cos(byaw), math.sin(byaw)
            lx, ly = c * (x - bx) + s * (y - by), -s * (x - bx) + c * (y - by)
            sx, sy = box["size"][:2]
            gap = math.hypot(max(abs(lx) - sx / 2, 0), max(abs(ly) - sy / 2, 0))
            if gap < 1.5 and (best is None or gap < best["gap_m"]):
                best = {"t": frame["t"], "name": box["name"], "gap_m": round(gap, 2)}
    return best


def person_pass(frames: list[dict]) -> dict | None:
    """The closest a walking person came right in front of the robot driving straight on."""
    best = None
    for before, frame in zip(frames, frames[5:], strict=False):
        x, y, _, yaw = frame["poses"]["rover"]
        if math.dist((x, y), before["poses"]["rover"][:2]) < 0.03:
            continue
        if abs(math.remainder(yaw - before["poses"]["rover"][3], math.tau)) > 0.03:
            continue  # turning: the camera swings and the person leaves the picture
        for name, pose in frame["poses"].items():
            if name == "rover":
                continue
            d = math.dist((x, y), pose[:2])
            bearing = math.remainder(math.atan2(pose[1] - y, pose[0] - x) - yaw, math.tau)
            if d < 2.5 and abs(bearing) < 0.6 and (best is None or d < best["distance_m"]):
                best = {"t": frame["t"], "name": name, "distance_m": round(d, 2)}
    return best


def aisle_pass(frames: list[dict], layout: dict) -> dict | None:
    """The first time the robot drives between two racks for a while, for the opening shot."""
    racks = [b for b in layout["racks"] if b["name"].startswith("rack")]
    racks.sort(key=lambda b: b["pose"][0])
    if not racks:
        return None
    since = None
    for before, frame in zip(frames, frames[5:], strict=False):
        x, y, _, _ = frame["poses"]["rover"]
        inside = racks[0]["pose"][0] < x < racks[-1]["pose"][0] and any(
            abs(y - b["pose"][1]) < b["size"][1] / 2 - 0.5 for b in racks
        )
        if inside and math.dist((x, y), before["poses"]["rover"][:2]) > 0.03:
            since = frame["t"] if since is None else since
            if frame["t"] - since >= 5.0:
                return {"t": since + 2.5}
        else:
            since = None
    return None


def anchors(events: dict) -> dict:
    """Named moments of the story; the edit refers to these and never to raw times."""
    found: dict[str, float] = {"run.start": events["start"], "run.end": events["end"]}
    speech = events["speech"]
    operator = [u for u in speech if u["who"] == "operator"]
    robot = [u for u in speech if u["who"] == "robot"]

    def mark(prefix, utterance):
        if utterance:
            found[f"{prefix}_start"] = utterance["start"]
            found[f"{prefix}_end"] = utterance["end"]
            # When the recorded audio, played at its natural pitch from _start, is over.
            seconds = utterance["wav_end_s"] - utterance["wav_start_s"]
            found[f"{prefix}_audio_end"] = utterance["start"] + seconds

    def first_said(after, fragment=""):
        return next(
            (u for u in robot if u["start"] >= after and fragment in u["text"].lower()), None
        )

    go = next((u for u in operator if u.get("action") == GO_TO), None)
    if go:
        place, t = go["place"].lower(), go["start"]
        mark("go.speech", go)
        mark("go.reply", first_said(go["end"]))
        for s in events["mission"]:
            if s["t"] >= t and s["state"] == EXPLORING:
                found.setdefault("explore.start", s["t"])
            if s["t"] >= t and s["state"] == SUCCEEDED and s["place"].lower() == place:
                found.setdefault("go.arrived", s["t"])
        for p in events["places"]:
            if p["t"] >= t and p["name"].lower() == place:
                found.setdefault("go.found", p["t"])
        if "go.arrived" in found:
            mark("go.arrival_say", first_said(found["go.arrived"] - 0.5, "arrived"))
    stop = next((u for u in operator if u.get("action") == STOP), None)
    if stop:
        mark("stop.speech", stop)
        moving = [u for u in operator if u.get("action") == GO_TO and u["start"] < stop["start"]]
        if moving:
            mark("stop.go", moving[-1])
        if events.get("stop_still") is not None:
            found["stop.still"] = events["stop_still"]
    home = next((u for u in operator if u.get("action") == RETURN_HOME), None)
    if home:
        mark("home.speech", home)
        mark("home.reply", first_said(home["end"]))
        for s in events["mission"]:
            if s["t"] >= home["start"] and s["state"] == SUCCEEDED:
                found.setdefault("home.arrived", s["t"])
    for key in ("pallet", "person", "aisle"):
        if events.get(key):
            found[f"{key}.pass"] = events[key]["t"]
    return {k: round(v, 3) for k, v in found.items()}


def write_wav(path: Path, pcm: array.array, rate: int) -> None:
    with wave.open(str(path), "wb") as out:
        out.setnchannels(1)
        out.setsampwidth(2)
        out.setframerate(rate)
        out.writeframes(pcm.tobytes())


def extract(run: Path, layout_file: Path) -> dict:
    layout = yaml.safe_load(layout_file.read_text(encoding="utf-8"))
    derived = run / "derived"
    for sub in ("speech", "robot"):
        (derived / sub).mkdir(parents=True, exist_ok=True)

    messages = read_bag(run / "run.mcap")
    clock = SimClock(
        [(t, m.clock.sec + m.clock.nanosec * 1e-9) for t, topic, m in messages if topic == "/clock"]
    )
    topics: dict[str, list] = {}
    for t, topic, m in messages:
        if topic != "/clock":
            topics.setdefault(topic, []).append((clock(t), m))
    missing = [t for t in REQUIRED if t != "/clock" and t not in topics]
    if missing:
        raise SystemExit(f"the bag lacks required topics: {', '.join(missing)}")

    with (derived / "console.jsonl").open("w", encoding="utf-8") as out:
        feed = sorted(
            ((t, topic, m) for topic in CONSOLE_TOPICS for t, m in topics.get(topic, [])),
            key=lambda item: item[0],
        )
        for t, topic, m in feed:
            out.write(json.dumps({"t": round(t, 4), "topic": topic, "msg": plain(m)}) + "\n")

    commands = topics.get("/voice/command", [])
    speech = []
    heard = group_audio(topics.get("/voice/audio_in", []))
    for index, utterance in enumerate(heard):
        bounds = speech_bounds(utterance)
        later = heard[index + 1]["parts"][0][0] if index + 1 < len(heard) else math.inf
        command = next((m for t, m in commands if utterance["parts"][0][0] <= t < later), None)
        name = f"speech/operator_{index:02d}.wav"
        write_wav(derived / name, utterance["pcm"], utterance["rate"])
        speech.append(
            {
                "who": "operator",
                "wav": name,
                "text": SPOTTED.get(command.transcript, command.transcript) if command else "",
                "action": command.action if command else 0,
                "place": command.place if command else "",
                **bounds,
            }
        )
    texts = topics.get("/voice/say", [])
    for index, utterance in enumerate(group_audio(topics.get("/voice/audio_out", []))):
        start = utterance["parts"][0][0]
        said = [m.data for t, m in texts if t <= start + 0.05]
        name = f"speech/robot_{index:02d}.wav"
        write_wav(derived / name, utterance["pcm"], utterance["rate"])
        seconds = len(utterance["pcm"]) / utterance["rate"]
        speech.append(
            {
                "who": "robot",
                "wav": name,
                "text": said[index] if index < len(said) else "",
                "start": start,
                "end": start + seconds,
                "wav_start_s": 0.0,
                "wav_end_s": seconds,
            }
        )
    speech.sort(key=lambda u: u["start"])

    mission = []
    for t, m in topics["/mission/status"]:
        if not mission or (mission[-1]["state"], mission[-1]["place"]) != (m.state, m.place):
            mission.append({"t": t, "state": m.state, "place": m.place})
    places, seen = [], set()
    for t, m in topics["/places"]:
        for p in m.places:
            if p.name not in seen:
                seen.add(p.name)
                places.append({"t": t, "name": p.name, "source": p.source})

    odometry, points = [], []
    for t, m in topics["/odometry/filtered"]:
        v, w = m.twist.twist.linear, m.twist.twist.angular
        odometry.append((t, math.hypot(v.x, v.y), abs(w.z)))
        here = (m.pose.pose.position.x, m.pose.pose.position.y)
        if not points or math.dist(points[-1], here) > 0.02:
            points.append(here)

    robot_frames = []
    for i, (t, m) in enumerate(topics["/camera/image_raw/compressed"]):
        name = f"robot/{i:06d}.{'png' if 'png' in m.format else 'jpg'}"
        (derived / name).write_bytes(bytes(m.data))
        robot_frames.append([round(t, 4), name])

    labels = {s["id"]: s["label"] for s in layout.get("signs", [])}
    detections = [
        {
            "t": round(t, 4),
            "tags": [
                {
                    "label": labels.get(d.id, str(d.id)),
                    "corners": [[round(c.x, 1), round(c.y, 1)] for c in d.corners],
                }
                for d in m.detections
            ],
        }
        for t, m in topics.get("/detections", [])
        if m.detections
    ]

    state_file = run / "state.jsonl"
    frames = []
    if state_file.exists():
        frames = [json.loads(x) for x in state_file.read_text().splitlines() if x]

    stop = next((u for u in speech if u.get("action") == STOP), None)
    still = stop_time(odometry, stop["start"]) if stop else None
    report_file = run / "report.json"
    report = json.loads(report_file.read_text()) if report_file.exists() else None
    events = {
        "synthetic": "/video/synthetic" in topics,
        "start": odometry[0][0],
        "end": odometry[-1][0],
        "state_start": frames[0]["t"] if frames else None,
        "state_end": frames[-1]["t"] if frames else None,
        "speech": speech,
        "mission": mission,
        "places": places,
        "stop_still": still,
        "pallet": low_obstacle_pass(frames, layout) if frames else None,
        "person": person_pass(frames) if frames else None,
        "aisle": aisle_pass(frames, layout) if frames else None,
        "metrics": {
            "distance_m": round(path_length(points), 1),
            "stop_reaction_s": round(still - stop["end"], 2) if still is not None else None,
        },
        "report": report,
        "robot_frames": robot_frames,
        "detections": detections,
    }
    events["anchors"] = anchors(events)
    (derived / "events.json").write_text(json.dumps(events), encoding="utf-8")
    return events


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    default = Path(__file__).parents[2] / "src/rover_gazebo/config/warehouse.yaml"
    parser.add_argument("--layout", type=Path, default=default)
    args = parser.parse_args()
    events = extract(args.run, args.layout)
    print(f"speech {len(events['speech'])}, anchors:")
    for name, t in sorted(events["anchors"].items(), key=lambda item: item[1]):
        print(f"  {t:8.2f} {name}")


if __name__ == "__main__":
    main()
