"""The same spoken sentence, four times, with the boxes somewhere else each time: real runs, live.

    ros2 run rover_benchmark four_ways run --seed 21 --out out/four_ways
    ros2 run rover_benchmark four_ways compose --seeds 21 22 23 24 --out out/four_ways

`run` starts the simulation, lets the robot drive to the place and back once, puts all three boxes
at places and angles drawn from the seed, plays a recorded sentence to the microphone topic and
films the run as it happens, with cameras that only the simulator knows. `compose` puts four such
films side by side on the same clock, which starts with the sentence. A run that fails is filmed and
labelled like any other.
"""

import argparse
import json
import math
import queue
import subprocess
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.image_pb2 import Image as GzImage
from gz.transport13 import Node as GzNode
from PIL import Image, ImageDraw, ImageFont

from rover_benchmark.arm_check import HANDLING
from rover_benchmark.place_check import PLACE, PlaceCheck
from rover_benchmark.scenario import StepFailed
from rover_benchmark.sim import Simulation, leave
from rover_gazebo import cameras
from rover_gazebo import layout as layout_lib
from rover_interfaces.msg import VoiceCommand

ITEM = "red box"
SENTENCE = f"bring the {ITEM} to {PLACE}"
VOICE = Path("/opt/rover/models/piper/en_US-ljspeech-medium.onnx")
START = {"x": -3.1, "y": -6.2, "yaw": -1.5708}  # in front of the table, looking at it
FPS = 10
WIDTH, HEIGHT = 800, 540
# Position and what is in the middle of the picture, world frame.
VIEWS = {
    "table": ((-1.75, -6.55, 1.05), (-3.05, -7.4, 0.42)),
    "place": ((2.0, -6.35, 1.0), (0.45, -7.4, 0.25)),
}
FOV = 0.95
LEFT = -2.2  # m: once the robot is east of this line, the second camera films
AFTER = 2.5  # s to go on filming when it is over


class SameVoice:
    """Always the same recording, made once with a synthetic voice."""

    def __init__(self, path: Path):
        self.path = path

    def chunks(self, text: str) -> tuple[list[np.ndarray], int]:
        from rover_voice.audio import read_wav, write_wav
        from rover_voice.tts import Speaker

        if not self.path.exists():
            speaker = Speaker(VOICE)
            write_wav(self.path, speaker.synthesize(text), speaker.sample_rate)
        pcm, rate = read_wav(self.path)
        pcm = np.concatenate([pcm, np.zeros(int(rate * 0.8), dtype=np.int16)])
        step = round(rate * 0.1)
        return [pcm[i : i + step] for i in range(0, len(pcm), step)], rate


class Film:
    """Two cameras in the running simulation. Only the one that is listened to is rendered."""

    def __init__(self, path: Path):
        self.gz = GzNode()
        self.frames = queue.Queue()
        self.view = None
        self.start = math.inf
        self.last = None
        self.missed = 0
        for name, (position, target) in VIEWS.items():
            settings = {"position": position, "look_at": target, "fov": FOV}
            image = {"width": WIDTH, "height": HEIGHT, "rate": FPS}
            model = cameras.camera_model(name, {"cameras": {name: settings}, "image": image})
            request = EntityFactory(sdf=f"<sdf version='1.9'>{model}</sdf>")
            ok, reply = self.gz.request(
                "/world/warehouse/create", request, EntityFactory, Boolean, 20000
            )
            if not (ok and reply.data):
                raise RuntimeError(f"no film camera {name}")
        self.encoder = subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "-", "-c:v", "libx264",
             "-crf", "16", "-preset", "veryfast", "-pix_fmt", "yuv420p", str(path)],
            stdin=subprocess.PIPE,
        )  # fmt: skip
        self.writer = threading.Thread(target=self.write)
        self.writer.start()

    def show(self, view: str) -> None:
        if view == self.view:
            return
        if self.view:
            self.gz.unsubscribe(f"film/{self.view}")
        self.view = view
        self.gz.subscribe(GzImage, f"film/{view}", self.on_image)

    def on_image(self, msg: GzImage) -> None:
        self.frames.put((msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, msg.data))

    def write(self) -> None:
        """Frame n of the film is n / FPS after the start; what is missing repeats the last one."""
        count, data = 0, None
        while (frame := self.frames.get()) is not None:
            t, data = frame
            due = round((t - self.start) * FPS) if t >= self.start else -1
            if due < count:
                continue
            self.missed += due - count
            for _ in range(due - count + 1):
                self.encoder.stdin.write(data)
            count = due + 1

    def close(self) -> None:
        self.gz.unsubscribe(f"film/{self.view}")
        self.frames.put(None)
        self.writer.join()
        self.encoder.stdin.close()
        self.encoder.wait()


class FourWays(PlaceCheck):
    film = None
    began = None
    traced = 0.0

    def __init__(self, layout: dict, seed: int):
        super().__init__(layout, seed)
        self.order = self.create_publisher(VoiceCommand, "voice/command", 10)

    def on_joints(self, msg) -> None:
        super().on_joints(msg)
        now = self.now()
        if self.began is None or now - self.traced < 0.05 or ITEM not in self.items:
            return
        self.traced = now
        place = self.in_grip(msg)
        if place is None:
            return
        angles = dict(zip(msg.name, msg.position, strict=True))
        *_, height, up = self.items[ITEM]
        self.trace.append(
            [round(v, 4) for v in (
                now - self.began, *(angles[f] for f in sorted(angles) if "gripper" in f), *place,
                height, math.degrees(math.acos(max(-1.0, min(1.0, up)))), self.arm_speed,
                math.degrees(sum(angles[f"arm_{n}_joint"] for n in ("shoulder", "elbow", "wrist"))
                             - math.pi),
            )]
        )  # fmt: skip

    def on_truth(self, msg) -> None:
        super().on_truth(msg)
        if self.film:
            self.film.show("place" if self.truth[0] > LEFT else "table")

    def look_round(self) -> None:
        """To the place and back, so that the film is not about searching for it. Typed."""
        for text, action, place in (
            (f"go to {PLACE}", VoiceCommand.GO_TO, PLACE),
            ("go back home", VoiceCommand.RETURN_HOME, "home"),
        ):
            since = len(self.statuses)
            self.say(text, action, place if place == PLACE else "")
            self.await_arrival(place, since)

    def say(self, text: str, *arguments, **options) -> float:
        if self.film and self.began is None:
            self.began = self.now()
            self.film.start = self.began
        return super().say(text, *arguments, **options)

    def carry(self) -> dict:
        """Only until the arm is folded with the box in it, for questions about the grip. The order
        goes straight to the mission: the speech programs only slow the simulation down here."""
        since = len(self.statuses)
        self.began = self.film.start = self.now()
        self.order.publish(
            VoiceCommand(action=VoiceCommand.DELIVER, item=ITEM, place=PLACE, confidence=1.0)
        )
        if not self.spin_until(lambda: self.status.state == HANDLING or self.failed(since), 120):
            raise StepFailed("never got to the table")
        if not self.spin_until(lambda: self.status.state != HANDLING or self.failed(since), 180):
            raise StepFailed("never finished at the table")
        self.wait(3.0)
        height, up = self.items[ITEM][2:]
        hangs_straight = up > math.cos(math.radians(30))  # it can turn over and still be held
        return {
            "ok": height > 0.2 and hangs_straight and not self.failed(since),
            "lifted": True,
            "hangs_at_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, up)))), 1),
        }

    def spread(self, exact: list[float] | None) -> list[dict]:
        """All boxes at places and angles of this seed, or the ordered one at an exact place and the
        others out of its way. Returns where they really stand."""
        self.trace = []
        if exact:
            if exact[0] < 0:  # it starts on the right: the others make way in this order
                blue, green = (n for n in sorted(self.names.values()) if n != ITEM)
                for item, along in ((ITEM, 0.29), (blue, 0.1), (green, -0.07)):
                    self.ask(item, along, 0.085, 0.0)
                    self.wait(0.5)  # until the box placer has seen it there
            self.ask(ITEM, *exact)
            if self.spots.refused:
                raise RuntimeError(self.spots.refused)
        else:
            for item in sorted(self.names.values()):
                self.put(item)
        self.wait(1.0)
        return [
            {"item": b.item, "along": round(b.along, 3), "inset": round(b.inset, 3),
             "turn": round(b.turn, 2)}
            for b in self.spots.boxes
        ]  # fmt: skip


def run(
    seed: int,
    out: Path,
    quality: str,
    exact: list[float] | None,
    name: str,
    carry_only: bool = False,
) -> dict:
    share = Path(get_package_share_directory("rover_gazebo"))
    layout = {**layout_lib.load(share / "config/warehouse.yaml"), "start": START}
    layout_file = (out / "layout.yaml").resolve()
    layout_file.write_text(yaml.safe_dump(layout))
    simulation = Simulation(
        out / f"{name}.log",
        "arm:=true",
        f"seed:={seed}",
        f"layout:={layout_file}",
        f"world_quality:={quality}",
        *(("speech:=false", "perception:=false", "rosbridge:=false") if carry_only else ()),
    )
    rclpy.init()
    node = film = None
    try:
        node = FourWays(layout, seed)
        ready = node.spin_until(
            lambda: node.truth and node.map and node.items and node.arm_joints and node.spots, 240
        )
        ears = node.order if carry_only else node.audio_in
        if not ready or not node.spin_until(lambda: ears.get_subscription_count() > 0, 90):
            raise RuntimeError("the robot did not come up")
        node.wait(8.0)
        if not carry_only:
            node.look_round()
        boxes = node.spread(exact)
        node.user = SameVoice(out / "sentence.wav")
        if not carry_only:
            node.user.chunks(SENTENCE)  # makes the recording if this is the first run
        node.film = film = Film(out / f"{name}.mp4")
        node.wait(1.0)
        wall, sim = time.monotonic(), node.now()
        node.watched = ITEM
        try:
            result = node.carry() if carry_only else node.deliver(ITEM, PLACE)
        except StepFailed as failure:
            result = {"ok": False, "why": str(failure)}
        finished = node.now()
        node.wait(AFTER)
        report = {
            "seed": seed,
            "sentence": SENTENCE,
            "heard": [u["heard"] for u in node.utterances],
            "boxes": boxes,
            "result": result,
            "seconds": round(finished - node.began, 1),
            "said": [(round(t - node.began, 1), text) for t, text in node.said if t >= node.began],
            "when_let_go": node.opened,
            "gripped": node.gripped,
            "collisions": node.collisions,
            "crashed_processes": simulation.crashed(),
            "told_where_the_boxes_are": sorted(node.listeners()),
            "real_time_factor": round((node.now() - sim) / (time.monotonic() - wall), 2),
        }
    finally:
        if film:
            film.close()
        leave(node)
        simulation.stop()
    # Seconds, both fingers, the box in the grip (along, between, below the pads), its height and
    # tilt in degrees, the fastest joint of the arm, the tilt of the hand in degrees.
    (out / f"{name}.trace.json").write_text(json.dumps(node.trace) + "\n")
    report["frames_repeated"] = film.missed
    (out / f"{name}.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report), flush=True)
    return report


def caption(report: dict) -> str:
    box = next(b for b in report["boxes"] if b["item"] == report["sentence"][10:17])
    side = "right" if box["along"] >= 0 else "left"
    return (
        f"{abs(box['along']) * 100:.0f} cm {side} of the middle, {box['inset'] * 100:.0f} cm from "
        f"the edge, turned {math.degrees(box['turn']):.0f}°"
    )


def verdict(report: dict) -> tuple[str, tuple[int, int, int]]:
    result, at = report["result"], f"{report['seconds']:.0f} s"
    if result["ok"]:
        off = result["off_target_m"] * 100
        return f"delivered after {at}, upright, {off:.0f} cm off target", (95, 211, 141)
    if result.get("lifted"):
        state = "upright" if result["standing_upright"] else "NOT upright"
        off = result["off_target_m"] * 100
        return f"FAILED: delivered after {at}, {state}, {off:.0f} cm off", (255, 138, 132)
    return f"FAILED after {at}: {result['why']}", (255, 138, 132)


def compose(seeds: list[int], out: Path, speed: int) -> None:
    reports = [json.loads((out / f"{s}.json").read_text()) for s in seeds]
    films = [cv2.VideoCapture(str(out / f"{s}.mp4")) for s in seeds]
    font = {n: ImageFont.load_default(size=n) for n in (22, 26, 30, 34)}
    head, gap = 74, 6
    size = (2 * WIDTH + gap, 2 * HEIGHT + gap + head)
    ink, dim, plate = (232, 238, 244), (152, 166, 182), (10, 14, 19)
    encoder = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{size[0]}x{size[1]}", "-r", str(FPS * speed), "-i", "-", "-r", "30",
         "-c:v", "libx264", "-crf", "20", "-preset", "medium", "-pix_fmt", "yuv420p",
         "-movflags", "+faststart", str(out / "four-ways.mp4")],
        stdin=subprocess.PIPE,
    )  # fmt: skip
    pictures = [None] * len(films)
    running = [True] * len(films)
    index = 0
    after = 0
    while after < 3 * FPS * speed:  # stands still for three seconds at the end
        for i, film in enumerate(films):
            ok, frame = film.read() if running[i] else (False, None)
            running[i] = running[i] and ok
            if ok:
                pictures[i] = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        if not any(running):
            after += 1
        else:
            index += 1
        now = index / FPS
        sheet = Image.new("RGB", size, plate)
        draw = ImageDraw.Draw(sheet)
        draw.text((18, 16), "“Bring the red box to area B.”", font=font[34], fill=(245, 183, 74))
        draw.text(
            (size[0] - 18, 8), f"{now:5.1f} s simulated", font=font[30], fill=ink, anchor="ra"
        )
        draw.text(
            (size[0] - 18, 46), f"four live simulator runs, same clock, shown at {speed}x",
            font=font[22], fill=dim, anchor="ra",
        )  # fmt: skip
        for i, (report, picture) in enumerate(zip(reports, pictures, strict=True)):
            x, y = (i % 2) * (WIDTH + gap), head + (i // 2) * (HEIGHT + gap)
            sheet.paste(picture, (x, y))
            draw.rectangle((x, y, x + WIDTH, y + 38), fill=plate)
            draw.text((x + 12, y + 5), f"seed {report['seed']}", font=font[26], fill=ink)
            draw.text((x + 122, y + 8), caption(report), font=font[22], fill=dim)
            text, colour = "", ink
            if now >= report["seconds"]:
                text, colour = verdict(report)
            else:
                said = [s for t, s in report["said"] if t <= now]
                text = f"Robot: {said[-1]}" if said else ""
            if text:
                draw.rectangle((x, y + HEIGHT - 40, x + WIDTH, y + HEIGHT), fill=plate)
                draw.text((x + 12, y + HEIGHT - 34), text, font=font[26], fill=colour)
        encoder.stdin.write(sheet.tobytes())
    sheet.save(out / "four-ways.jpg", quality=85)
    encoder.stdin.close()
    encoder.wait()


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    commands = parser.add_subparsers(dest="command", required=True)
    one = commands.add_parser("run")
    one.add_argument("--seed", type=int, required=True)
    one.add_argument("--quality", choices=("low", "high"), default="low", help="world detail")
    one.add_argument("--place", type=float, nargs=3, metavar=("ALONG", "INSET", "TURN"),
                     help="exactly here instead of drawn from the seed: m, m, rad")  # fmt: skip
    one.add_argument("--carry-only", action="store_true", help="stop once the box is on board")
    one.add_argument("--name", help="of the files, default: the seed")
    all_ = commands.add_parser("compose")
    all_.add_argument("--seeds", type=int, nargs=4, required=True)
    all_.add_argument("--speed", type=int, default=4)
    for command in (one, all_):
        command.add_argument("--out", type=Path, default=Path("out/four_ways"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if args.command == "compose":
        compose(args.seeds, args.out, args.speed)
        return
    report = run(
        args.seed, args.out, args.quality, args.place, args.name or str(args.seed), args.carry_only
    )
    raise SystemExit(0 if report["result"]["ok"] else 1)
