"""One uncut take: a spoken order, one camera that follows, a running clock, to the put-down.

    ros2 run rover_benchmark one_take --out out/one_take

Starts the simulation, says the sentence with a synthetic voice into the robot's microphone topic
and films it live: every frame is rendered while the physics run; nothing is replayed or cut. The
film plays at simulated speed and shows the simulated time and how fast the simulation ran. A frame
that went missing stays missing and is counted. Writes take.mp4 and take.json; a take that fails is
kept, too.
"""

import argparse
import array
import json
import math
import queue
import subprocess
import threading
import time
import wave
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.image_pb2 import Image as GzImage
from gz.msgs10.physics_pb2 import Physics
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node as GzNode
from PIL import Image, ImageDraw, ImageFont

from rover_benchmark.arm_check import ArmCheck
from rover_benchmark.sim import Simulation, leave
from rover_benchmark.speech import VOICES, User
from rover_gazebo import cameras, scenery
from rover_gazebo import layout as layout_lib
from rover_gazebo.film_chase import pose_message
from rover_interfaces.msg import MissionStatus, VoiceCommand

# Behind the robot and to its left, so that arm, table and box are all in the picture.
CAMERA = {"distance": 3.0, "height": 1.5, "ahead": 0.35, "aim_height": 0.6,
          "position_lag": 0.9, "heading_lag": 4.0}  # fmt: skip
SIDE = 0.8  # rad
FOV = 0.95
BAND = 0.0625  # of the width, under the picture, for words and clock
PLACE_OF_BOXES = "pick-up table"
INK, DIM, PERSON = (238, 243, 246), (140, 152, 160), (255, 190, 90)


def camera_sdf(width: int, height: int, rate: int) -> str:
    return f"""<sdf version='1.9'><model name='one_take'><static>true</static><link name='link'>
<sensor name='camera' type='camera'><topic>one_take</topic><update_rate>{rate}</update_rate>
<always_on>true</always_on><camera><visibility_mask>{scenery.EVERYTHING}</visibility_mask>
<horizontal_fov>{FOV}</horizontal_fov><image><width>{width}</width><height>{height}</height>
<anti_aliasing>8</anti_aliasing></image><clip><near>0.05</near><far>80</far></clip></camera>
</sensor></link></model></sdf>"""


def real_time_factor(marks) -> float:
    """Simulated per real seconds over the marks (simulated, real) of the last few seconds."""
    (s0, w0), (s1, w1) = marks[0], marks[-1]
    return (s1 - s0) / (w1 - w0) if w1 > w0 else 0.0


def handling(heights) -> dict[str, float]:
    """When a box left the table and when it stood on the floor, from (simulated s, its height)."""
    found, table = {}, heights[0][1] if heights else 0.0
    for t, height in heights:
        if "lifted" not in found:
            if height > table + 0.03:
                found["lifted"] = t
        elif height < 0.01:
            return found | {"put_down": t}
    return found


def after(clips, now: float) -> float:
    """When a loudspeaker starts the next sentence: one after the other, like the console."""
    return max([now, *(start + len(samples) / rate for start, samples, rate, *_ in clips)])


def mix(clips, duration: float, rate: int) -> np.ndarray:
    """Speech (start in s, samples, sample rate) on one track, added up where they overlap."""
    track = np.zeros(int(duration * rate) + 1)
    for start, samples, own in clips:
        count = int(len(samples) * rate / own)
        sound = np.interp(np.arange(count) * own / rate, np.arange(len(samples)), samples)
        first = max(0, int(start * rate))
        sound = sound[: max(0, len(track) - first)]
        track[first : first + len(sound)] += sound
    return np.clip(track, -32767, 32767).astype(np.int16)


class Take(ArmCheck):
    def __init__(self, layout: dict, user: User, out: Path, size, rate: int):
        super().__init__(layout)
        self.user, self.out, self.size, self.rate = user, out, size, rate
        self.film = queue.Queue()
        self.stamps = []  # (simulated s, real s) of every frame
        self.marks = deque(maxlen=4 * rate)
        self.words = []  # (simulated s, text, colour)
        self.heard = []  # (simulated s, samples, sample rate, whether the sentence goes on)
        self.voiced = 0  # how many of the robot's sentences have been heard
        self.heights = []  # (simulated s, height of the box that was asked for)
        self.first = self.last = None
        self.frames = self.missing = 0
        self.rolling = True
        self.chase = cameras.Chase(CAMERA, layout)
        self.view, self.moved = None, threading.Event()
        self.waiting = 0  # pictures, the most that ever waited to be written
        self.gz = GzNode()
        self.gz.subscribe(GzImage, "one_take", self.on_frame)
        self.scale = size[0] / 1920
        self.band = 2 * round(size[0] * BAND / 2)
        self.font = {n: ImageFont.load_default(size=n * self.scale) for n in (20, 34, 44)}

    def note_height(self, item: str) -> None:
        if item in self.items:
            self.heights.append((self.now(), self.items[item][2]))

    def moments(self) -> dict:
        """What happened when, in seconds of the film: for whoever cuts something out of it."""
        orders = [t for t, text, _ in self.words if text.startswith("Person: ")]
        found = {"order": orders[0]} if orders else {}
        found |= handling(self.heights)
        return {
            "moments": {name: round(t - self.first, 2) for name, t in found.items()},
            "words": [[round(t - self.first, 2), text] for t, text, _ in self.words],
        }

    # -- picture ----------------------------------------------------------------------------------

    def on_frame(self, msg: GzImage) -> None:
        if not self.rolling:  # nobody writes them any more, they would only fill the memory
            return
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        self.film.put((t, time.monotonic(), msg.data))
        self.waiting = max(self.waiting, self.film.qsize())
        if self.truth:
            x, y, yaw = self.truth
            self.view = self.chase.update(x, y, yaw + SIDE, 1 / self.rate)
            self.moved.set()

    def carry_camera(self) -> None:
        """In a thread of its own: pictures must get through while it waits for an answer."""
        while self.rolling:
            if self.moved.wait(0.5):
                self.moved.clear()
                message = pose_message("one_take", self.view)
                self.gz.request("/world/warehouse/set_pose", message, Pose, Boolean, 200)

    def slow_down(self, pace: float) -> None:
        """The picture costs so much that the robot's programs fall behind the simulation."""
        physics = Physics(max_step_size=0.004, real_time_factor=pace)
        ok, reply = self.gz.request(
            "/world/warehouse/set_physics", physics, Physics, Boolean, 10000
        )
        if not (ok and reply.data):
            raise RuntimeError("the simulator did not take the pace")

    def start_camera(self) -> None:
        factory = EntityFactory(sdf=camera_sdf(*self.size, self.rate))
        service = "/world/warehouse/create"
        ok, reply = self.gz.request(service, factory, EntityFactory, Boolean, 60000)
        if not (ok and reply.data):
            raise RuntimeError("the simulator did not take the camera")
        # While the robot runs the pictures are only stored, cheaply: what cannot be written in time
        # piles up in memory, 5.5 MB each. finish() adds the band.
        self.encoder = self.encode(self.size, "raw.mp4", "ultrafast", 14)
        self.writer = threading.Thread(target=self.write)
        self.writer.start()
        threading.Thread(target=self.carry_camera, daemon=True).start()

    def encode(self, size, name: str, preset: str, crf: int) -> subprocess.Popen:
        return subprocess.Popen(
            ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{size[0]}x{size[1]}", "-r", str(self.rate), "-i", "-", "-c:v", "libx264",
             "-crf", str(crf), "-preset", preset, "-pix_fmt", "yuv420p", str(self.out / name)],
            stdin=subprocess.PIPE,
        )  # fmt: skip

    def write(self) -> None:
        while self.rolling or not self.film.empty():
            try:
                t, wall, data = self.film.get(timeout=0.5)
            except queue.Empty:
                continue
            self.first = t if self.first is None else self.first
            if self.last is not None:
                self.missing += max(0, round((t - self.last) * self.rate) - 1)
            self.last = t
            self.stamps.append((t, wall))
            self.encoder.stdin.write(data)
            self.frames += 1
        self.encoder.stdin.close()
        self.encoder.wait()

    def add_band(self) -> None:
        """The film again, now with the words, the clock and the speed under each picture."""
        width, height = self.size
        source = subprocess.Popen(
            ["ffmpeg", "-loglevel", "error", "-i", str(self.out / "raw.mp4"), "-f", "rawvideo",
             "-pix_fmt", "rgb24", "-"],
            stdout=subprocess.PIPE,
        )  # fmt: skip
        target = self.encode((width, height + self.band), "banded.mp4", "fast", 18)
        for t, wall in self.stamps:
            data = source.stdout.read(width * height * 3)
            if len(data) < width * height * 3:
                raise RuntimeError("raw.mp4 is shorter than what was filmed")
            self.marks.append((t, wall))
            target.stdin.write(self.compose(t, data).tobytes())
        target.stdin.close()
        source.stdout.close()
        source.wait()
        if target.wait():
            raise RuntimeError("the film with its band could not be written")

    def compose(self, t: float, data: bytes) -> Image.Image:
        width, height = self.size
        picture = Image.new("RGB", (width, height + self.band), (14, 18, 22))
        picture.paste(Image.frombytes("RGB", self.size, data), (0, 0))
        draw = ImageDraw.Draw(picture)
        k, right = self.scale, width - 24 * self.scale
        recent = [w for w in self.words if 0 <= t - w[0] < 6.0][-2:]
        for i, (_, text, colour) in enumerate(recent):
            draw.text((24 * k, height + (14 + 46 * i) * k), text, font=self.font[34], fill=colour)
        clock = f"{t - self.first:.1f} s"
        draw.text((right, height + 10 * k), clock, font=self.font[44], fill=INK, anchor="ra")
        speed = f"simulated time, running at {real_time_factor(self.marks):.2f} of real time"
        draw.text((right, height + 62 * k), speed, font=self.font[20], fill=DIM, anchor="ra")
        made = "one take, live, with physics; no cuts, played at simulated speed"
        draw.text((right, height + 88 * k), made, font=self.font[20], fill=DIM, anchor="ra")
        return picture

    # -- sound ------------------------------------------------------------------------------------

    def on_say(self, msg) -> None:
        super().on_say(msg)
        self.words.append((self.now(), f"Robot: {msg.data}", INK))

    def on_audio_out(self, msg) -> None:
        super().on_audio_out(msg)
        samples = np.array(msg.samples, dtype=np.int16)
        if self.heard and self.heard[-1][3]:  # the sentence goes on
            start, before, rate, _ = self.heard[-1]
            self.heard[-1] = (start, np.concatenate([before, samples]), rate, not msg.last)
        else:
            start = after(self.heard, self.now())
            self.heard.append((start, samples, msg.sample_rate, not msg.last))
            silent = [i for i, (_, text, _) in enumerate(self.words) if text.startswith("Robot: ")]
            if self.voiced < len(silent):  # the words appear when they are heard
                index = silent[self.voiced]
                self.words[index] = (start, *self.words[index][1:])
                self.voiced += 1

    def speak(self, sentence: str) -> None:
        """Into the robot's microphone, and into the film as a person would be heard."""
        blocks, rate = self.user.chunks(sentence)
        self.heard.insert(0, (self.now(), np.concatenate(blocks), rate, False))
        self.words.append((self.now(), f"Person: {sentence}", PERSON))
        self.send_audio(sentence)

    def cut(self) -> None:
        self.rolling = False
        self.writer.join()

    def finish(self) -> None:
        self.add_band()
        clips = [(start - self.first, s, r) for start, s, r, _ in self.heard]
        sound = mix(clips, self.frames / self.rate, 22050)
        with wave.open(str(self.out / "sound.wav"), "wb") as file:
            file.setnchannels(1)
            file.setsampwidth(2)
            file.setframerate(22050)
            file.writeframes(array.array("h", sound).tobytes())
        subprocess.run(
            ["ffmpeg", "-y", "-loglevel", "error", "-i", str(self.out / "banded.mp4"), "-i",
             str(self.out / "sound.wav"), "-c:v", "copy", "-c:a", "aac", "-movflags", "+faststart",
             "-shortest", str(self.out / "take.mp4")],
            check=True,
        )  # fmt: skip

    # -- the scene --------------------------------------------------------------------------------

    def play(self, sentence: str, item: str, place: str, limit: float) -> dict:
        # Once it has seen the table it stands beside: otherwise it goes to look for it.
        self.spin_until(lambda: PLACE_OF_BOXES in self.places, 20)
        self.wait(2.0)
        since, count = len(self.statuses), len(self.commands)
        self.speak(sentence)
        self.spin_until(lambda: len(self.commands) > count, 20)
        got = self.commands[count] if len(self.commands) > count else None

        def done() -> bool:
            self.note_height(item)
            return self.failed(since) or self.status.state == MissionStatus.SUCCEEDED

        understood = bool(got) and (got.action, got.item) == (VoiceCommand.DELIVER, item)
        ended = understood and self.spin_until(done, limit)
        self.wait(3.0)
        x, y, height, up = self.items[item]
        off = min(math.hypot(x - a, y - b) for a, b in self.wanted(place))
        return {
            "sentence": sentence,
            "heard": got.transcript if got else "",
            "delivered": bool(ended) and not self.failed(since) and height < 0.01 and up > 0.99,
            "off_target_m": round(off, 3),
            "robot_said": self.said,
            "collisions": self.collisions,
        }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/one_take"))
    parser.add_argument("--item", default="red box")
    parser.add_argument("--place", default="area b")
    parser.add_argument("--layout", type=Path, help="for example one that starts near the table")
    parser.add_argument(
        "--start", type=float, nargs=3, metavar=("X", "Y", "YAW"),
        help="where the robot starts; -3.2 -6.55 -1.5708 is 1 m in front of the table",
    )  # fmt: skip
    parser.add_argument("--quality", choices=("low", "high"), default="high")
    parser.add_argument("--size", type=int, nargs=2, default=(1920, 960), help="without the band")
    parser.add_argument("--rate", type=int, default=25, help="frames per simulated second")
    parser.add_argument("--pace", type=float, default=0.5, help="at most this much of real time")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--limit", type=float, default=600.0, help="simulated s for the delivery")
    parser.add_argument("--models", type=Path, default=Path("out/models"))
    script = Path("src/rover_voice/scripts/download_models.py")
    parser.add_argument("--download-script", type=Path, default=script)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    share = Path(get_package_share_directory("rover_gazebo"))
    layout_file = (args.layout or share / "config/warehouse.yaml").resolve()
    layout = layout_lib.load(layout_file)
    if args.start:
        layout["start"] = dict(zip(("x", "y", "yaw"), args.start, strict=True))
        layout_file = (args.out / "layout.yaml").resolve()
        layout_file.write_text(yaml.safe_dump(layout))
    user = User(VOICES[0], args.download_script, args.models)
    simulation = Simulation(
        args.out / "launch.log", "arm:=true", "rosbridge:=false", f"seed:={args.seed}",
        f"layout:={layout_file}", f"world_quality:={args.quality}",
    )  # fmt: skip
    rclpy.init()
    node = None
    try:
        node = Take(layout, user, args.out, tuple(args.size), args.rate)
        node.await_robot()
        node.slow_down(args.pace)
        node.start_camera()
        node.spin_until(lambda: node.frames > args.rate, 60)
        sentence = f"Bring the {args.item} to {args.place.replace('area b', 'area B')}."
        report = node.play(sentence, args.item, args.place, args.limit)
        node.cut()
        report |= {"seed": args.seed, "frames": node.frames, "frames_missing": node.missing}
        report["frames_waiting"] = node.waiting
        report |= node.moments()
        report["crashed_processes"] = simulation.crashed()
    finally:
        if node:
            node.rolling = False
        leave(node)
        simulation.stop()
    node.finish()  # needs no robot any more, and now the processor is free for it
    (args.out / "take.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "robot_said"}))
    raise SystemExit(0 if report["delivered"] and not report["collisions"] else 1)
