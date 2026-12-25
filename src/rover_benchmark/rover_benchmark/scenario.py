"""The whole demo, scripted: no map, spoken commands, judged against ground truth.

    ros2 run rover_benchmark scenario --out out/scenario --variant 0 --input audio

Starts the simulation itself (or uses a running one with --attach, which needs ground_truth:=true),
talks to the robot through /voice/text_in or /voice/audio_in, and exits 0 only if every step
succeeds without touching anything. Ground truth is used to judge, never to steer.
"""

import argparse
import array
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as NavPath
from PIL import ImageDraw
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from rover_benchmark import geometry
from rover_benchmark.nav_check import grid_image
from rover_gazebo import layout as layout_lib
from rover_interfaces.msg import AudioChunk, MissionStatus, PlaceArray, VoiceCommand

# Which areas each variant asks for, and with which voice and sensor noise.
VARIANTS = [
    {"first": "area c", "second": "area a", "seed": 1, "voice": 0},
    {"first": "area b", "second": "area d", "seed": 2, "voice": 1},
    {"first": "area d", "second": "area a", "seed": 3, "voice": 2},
    {"first": "area a", "second": "area c", "seed": 4, "voice": 0},
    {"first": "area c", "second": "charging station", "seed": 5, "voice": 1},
]
STANDING_DISTANCE = 0.8  # in front of either face of a sign
AREA_RADIUS = 1.0  # the robot has reached an area within this of a standing point
HOME_RADIUS = 0.8
SAVE_TOLERANCE = 0.5
PERSON_RADIUS = 0.2
SEARCH_TIMEOUT = 600.0  # simulated seconds, exploring included
STILL = 0.03  # m/s and rad/s below which the robot is standing

NAVIGATING = MissionStatus.NAVIGATING
EXPLORING = MissionStatus.EXPLORING
ARRIVED = MissionStatus.SUCCEEDED

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class StepFailed(Exception):
    pass


class Scenario(Node):
    def __init__(self, layout: dict, user=None):
        super().__init__("scenario", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.layout = layout
        self.user = user
        signs = [
            layout_lib.Box(f"sign_{s['id']}", *s["pose"], 0.02, 0.4, 0.76) for s in layout["signs"]
        ]
        self.boxes = layout_lib.all_boxes(layout) + signs
        self.people = {}
        self.truth = None
        self.speed = 0.0
        self.turn = 0.0
        self.still_since = None  # sim time, None while the robot moves
        self.driven_at_speech_end = 0.0
        self.driven = 0.0
        self.track = []
        self.clearance = (math.inf, "")
        self.collisions = []
        self.touching = set()
        self.status = None
        self.statuses = []  # (sim time, state, place)
        self.said = []  # (sim time, text)
        self.commands = []
        self.places = {}
        self.map = None
        self.audio_out = 0
        self.plans = 0
        self.utterances = []
        self.wall_factor = 3.0  # wall seconds allowed per simulated second

        self.text_in = self.create_publisher(String, "voice/text_in", 10)
        self.audio_in = self.create_publisher(AudioChunk, "voice/audio_in", 200)
        self.create_subscription(Odometry, "ground_truth/odom", self.on_truth, 20)
        self.create_subscription(MissionStatus, "mission/status", self.on_status, LATCHED)
        self.create_subscription(String, "voice/say", self.on_say, 50)
        self.create_subscription(VoiceCommand, "voice/command", self.commands.append, 10)
        self.create_subscription(PlaceArray, "places", self.on_places, LATCHED)
        self.create_subscription(OccupancyGrid, "map", lambda m: setattr(self, "map", m), LATCHED)
        self.create_subscription(AudioChunk, "voice/audio_out", self.on_audio_out, 200)
        self.create_subscription(NavPath, "plan", self.on_plan, 10)

        # People have no ROS topics; ask the simulator directly.
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, "/world/warehouse/dynamic_pose/info", self.on_dynamic_poses)

    # -- observations ---------------------------------------------------------------------------

    def on_dynamic_poses(self, msg):
        names = {p["name"] for p in self.layout["people"]}
        self.people = {p.name: (p.position.x, p.position.y) for p in msg.pose if p.name in names}

    def on_truth(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.truth:
            self.driven += math.hypot(p.x - self.truth[0], p.y - self.truth[1])
        self.truth = (p.x, p.y, yaw)
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.turn = abs(msg.twist.twist.angular.z)
        if not self.still():
            self.still_since = None
        elif self.still_since is None:
            self.still_since = self.now()
        if not self.track or math.dist(self.track[-1][:2], self.truth[:2]) > 0.05:
            self.track.append(self.truth)
        points = geometry.footprint_points(*self.truth)
        for box in self.boxes:
            if math.hypot(box.x - p.x, box.y - p.y) < max(box.size_x, box.size_y) / 2 + 1.0:
                self.note_clearance(geometry.box_clearance(points, box), box.name)
        for name, (x, y) in self.people.items():
            self.note_clearance(geometry.disc_clearance(points, x, y, PERSON_RADIUS), name)

    def note_clearance(self, value: float, name: str):
        if value < self.clearance[0]:
            self.clearance = (value, name)
        if value > 0.05:
            self.touching.discard(name)
        elif value <= 0.0 and name not in self.touching:
            self.touching.add(name)
            self.collisions.append(
                {"with": name, "at": [round(v, 2) for v in self.truth[:2]], "t": self.stamp()}
            )

    def on_status(self, msg: MissionStatus):
        self.status = msg
        entry = (msg.state, msg.place.lower())
        if not self.statuses or self.statuses[-1][1:] != entry:
            self.statuses.append((self.stamp(), *entry))

    def on_say(self, msg: String):
        self.said.append((self.stamp(), msg.data))
        print(f"[{self.stamp():7.1f}] robot: {msg.data}", flush=True)

    def on_places(self, msg: PlaceArray):
        self.places = {p.name.lower(): p for p in msg.places}

    def on_audio_out(self, msg: AudioChunk):
        self.audio_out += len(msg.samples)

    def on_plan(self, msg: NavPath):
        self.plans += 1

    # -- time -----------------------------------------------------------------------------------

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def stamp(self) -> float:
        return round(self.now(), 2)

    def spin_until(self, condition, sim_timeout: float) -> bool:
        start = self.now()
        wall_deadline = time.monotonic() + sim_timeout * self.wall_factor
        while not condition():
            if self.now() - start > sim_timeout or time.monotonic() > wall_deadline:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def wait(self, seconds: float):
        self.spin_until(lambda: False, seconds)

    def still(self) -> bool:
        return self.speed < STILL and self.turn < STILL

    # -- speaking -------------------------------------------------------------------------------

    def say(self, text: str, action: int, place: str = "", attempts: int = 3) -> float:
        """Says it until understood, as a person would. Returns when the last word was said."""
        print(f"[{self.stamp():7.1f}] user: {text}", flush=True)
        for attempt in range(1, attempts + 1):
            count = len(self.commands)
            ended = self.send_audio(text) if self.user else self.send_text(text)
            if attempt == 1:
                self.first_ended, self.first_driven = ended, self.driven_at_speech_end
            self.spin_until(lambda count=count: len(self.commands) > count, 30)
            got = self.commands[count] if len(self.commands) > count else None
            ok = bool(got) and got.action == action and got.place.lower() == place
            self.utterances.append(
                {
                    "said": text,
                    "heard": got.transcript if got else "",
                    "understood": ok,
                    "attempt": attempt,
                }
            )
            if ok:
                return ended
            print(f"[{self.stamp():7.1f}] not understood: {got and got.transcript!r}", flush=True)
            self.wait(3.0)
        raise StepFailed(f"never understood {text!r}")

    def send_text(self, text: str) -> float:
        self.driven_at_speech_end = self.driven
        self.text_in.publish(String(data=text))
        return self.now()

    def send_audio(self, text: str) -> float:
        blocks, rate = self.user.chunks(text)
        speech_end = len(blocks) - int(0.8 / 0.1)
        ended = self.now()
        due = time.monotonic()
        for index, block in enumerate(blocks):
            message = AudioChunk(sample_rate=rate, last=index == len(blocks) - 1)
            message.header.stamp = self.get_clock().now().to_msg()
            message.samples = array.array("h", block.tobytes())
            self.audio_in.publish(message)
            if index == speech_end:
                ended = self.now()
                self.driven_at_speech_end = self.driven
            due += len(block) / rate
            while time.monotonic() < due:
                rclpy.spin_once(self, timeout_sec=0.01)
        return ended

    # -- judging --------------------------------------------------------------------------------

    def area_error(self, name: str) -> float:
        """True distance to the nearer standing point of the area's (double-sided) sign."""
        sign = next(s for s in self.layout["signs"] if s["name"] == name)
        x, y, yaw = sign["pose"]
        return min(
            math.hypot(
                self.truth[0] - x - side * STANDING_DISTANCE * math.cos(yaw),
                self.truth[1] - y - side * STANDING_DISTANCE * math.sin(yaw),
            )
            for side in (1.0, -1.0)
        )

    def home_error(self) -> float:
        start = self.layout["start"]
        return math.hypot(self.truth[0] - start["x"], self.truth[1] - start["y"])

    def await_arrival(self, place: str, since: int) -> None:
        """Waits for the mission to succeed or fail on `place`, then for the robot to stand."""

        def ended():
            return any(
                state in (ARRIVED, MissionStatus.FAILED) and name == place
                for _, state, name in self.statuses[since:]
            )

        if not self.spin_until(ended, SEARCH_TIMEOUT):
            raise StepFailed(f"no arrival at {place} within {SEARCH_TIMEOUT:.0f} s")
        if self.status.state != ARRIVED:
            raise StepFailed(f"gave up on {place}: {self.status.detail}")
        self.spin_until(self.still, 5)
        self.wait(2.0)  # for the announcement

    def heard_since(self, index: int, fragment: str) -> bool:
        return any(fragment in text.lower() for _, text in self.said[index:])

    def moving_towards(self, place: str, distance: float) -> None:
        """Waits until the robot is well under way to (or looking for) `place`."""
        start = self.driven
        if not self.spin_until(
            lambda: self.driven - start > distance and self.speed > 0.15, SEARCH_TIMEOUT / 2
        ):
            raise StepFailed(f"never got under way to {place}")

    # -- steps ----------------------------------------------------------------------------------

    def go_to_unseen(self, place: str) -> dict:
        known = place in self.places
        said, since = len(self.said), len(self.statuses)
        self.say(f"go to {place}", VoiceCommand.GO_TO, place)
        self.spin_until(lambda: self.heard_since(said, "."), 10)
        announced = self.heard_since(said, "haven't seen")
        self.await_arrival(place, since)
        explored = any(state == EXPLORING for _, state, _ in self.statuses[since:])
        result = {
            "error_m": round(self.area_error(place), 2),
            "was_known": known,
            "explored": explored,
            "said_not_seen": announced,
            "said_arrived": self.heard_since(said, "arrived"),
        }
        result["ok"] = result["error_m"] <= AREA_RADIUS and result["said_arrived"]
        if not known:
            result["ok"] &= announced and explored
        return result

    def stop_midway(self, place: str) -> dict:
        self.say(f"go to {place}", VoiceCommand.GO_TO, place)
        self.moving_towards(place, 1.5)
        ended = self.say("stop", VoiceCommand.STOP, attempts=5)
        stopped = self.spin_until(self.still, 10)
        halted = self.still_since if stopped else self.now()
        position = self.truth
        self.wait(5.0)
        drift = math.dist(position[:2], self.truth[:2])
        return {
            "ok": stopped and drift < 0.1 and self.status.state == MissionStatus.IDLE,
            # From the end of the word; the second pair counts from the first time it was said.
            "reaction_s": round(max(halted - ended, 0.0), 2),
            "reaction_from_first_word_s": round(max(halted - self.first_ended, 0.0), 2),
            "travel_after_word_m": round(self.driven - self.first_driven, 2),
            "drift_m": round(drift, 2),
        }

    def pause_and_carry_on(self, place: str) -> dict:
        since = len(self.statuses)
        said = len(self.said)
        self.say(f"go to {place}", VoiceCommand.GO_TO, place)
        paused = None
        # A short drive may be over before there is anything to pause.
        start = self.driven
        self.spin_until(
            lambda: (self.driven - start > 1.0 and self.speed > 0.15)
            or any(s == ARRIVED for _, s, _ in self.statuses[since:]),
            SEARCH_TIMEOUT / 2,
        )
        if self.status.state in (NAVIGATING, EXPLORING):
            ended = self.say("pause", VoiceCommand.PAUSE)
            stopped = self.spin_until(self.still, 10)
            paused = round(max((self.still_since or self.now()) - ended, 0.0), 2)
            self.wait(3.0)
            if not (stopped and self.status.state == MissionStatus.PAUSED):
                raise StepFailed("did not pause")
            since = len(self.statuses)
            self.say("carry on", VoiceCommand.RESUME)
        self.await_arrival(place, since)
        error = self.area_error(place)
        return {
            "ok": error <= AREA_RADIUS and self.heard_since(said, "arrived"),
            "error_m": round(error, 2),
            "pause_reaction_s": paused,
        }

    def remember(self, name: str) -> dict:
        said = len(self.said)
        truth = self.truth
        self.say(f"remember this spot as the {name}", VoiceCommand.REMEMBER, name)
        self.spin_until(lambda: name in self.places and self.heard_since(said, "got it"), 10)
        place = self.places.get(name)
        if not place:
            return {"ok": False}
        x, y, _ = geometry.to_map(self.layout["start"], *truth)
        error = math.hypot(place.pose.position.x - x, place.pose.position.y - y)
        return {"ok": error <= SAVE_TOLERANCE, "map_error_m": round(error, 2)}

    def go_home(self) -> dict:
        since, said = len(self.statuses), len(self.said)
        self.say("go back home", VoiceCommand.RETURN_HOME)
        self.await_arrival("home", since)
        error = self.home_error()
        return {
            "ok": error <= HOME_RADIUS and self.heard_since(said, "started"),
            "error_m": round(error, 2),
        }

    def go_to_saved(self, name: str, spot: tuple) -> dict:
        if name not in self.places:
            return {"ok": False, "why": "skipped, the place was never saved"}
        since = len(self.statuses)
        self.say(f"go to the {name}", VoiceCommand.GO_TO, name)
        self.await_arrival(name, since)
        error = math.dist(spot[:2], self.truth[:2])
        return {"ok": error <= HOME_RADIUS, "error_m": round(error, 2)}

    def run(self, variant: dict) -> list[dict]:
        first, second = variant["first"], variant["second"]
        spot = {}

        def save():
            spot["truth"] = self.truth
            return self.remember("coffee corner")

        steps = [
            (f"go to unseen {first}", lambda: self.go_to_unseen(first)),
            (f"stop on the way to {second}", lambda: self.stop_midway(second)),
            (f"go to {second}, pause, carry on", lambda: self.pause_and_carry_on(second)),
            ("remember the coffee corner", save),
            ("go back home", self.go_home),
            ("go to the coffee corner", lambda: self.go_to_saved("coffee corner", spot["truth"])),
        ]
        results = []
        for name, step in steps:
            print(f"=== {name}", flush=True)
            started, driven = self.now(), self.driven
            self.clearance = (math.inf, "")
            try:
                result = step()
            except StepFailed as failure:
                result = {"ok": False, "why": str(failure)}
                # Leave the robot idle for the next step.
                self.send_text("stop")
                self.wait(3.0)
            except KeyError as missing:
                result = {"ok": False, "why": f"skipped, {missing} was never saved"}
            result = {
                "step": name,
                **result,
                "seconds": round(self.now() - started, 1),
                "driven_m": round(self.driven - driven, 1),
                "min_clearance_m": round(self.clearance[0], 3),
                "closest_to": self.clearance[1],
            }
            results.append(result)
            print(json.dumps(result), flush=True)
        return results

    def save_images(self, out: Path):
        if self.map is None:
            return
        image, pixel = grid_image(self.map)
        overlay = image.convert("RGB")
        draw = ImageDraw.Draw(overlay)
        start = self.layout["start"]

        def to_pixel(x, y):
            return pixel(*geometry.to_map(start, x, y)[:2])

        if len(self.track) > 1:
            draw.line([to_pixel(x, y) for x, y, _ in self.track], fill=(220, 0, 0), width=2)
        for sign in self.layout["signs"]:
            x, y = to_pixel(*sign["pose"][:2])
            draw.ellipse([x - 4, y - 4, x + 4, y + 4], fill=(0, 160, 0))
            draw.text((x + 5, y - 5), sign["label"], fill=(0, 100, 0))
        for place in self.places.values():
            x, y = pixel(place.pose.position.x, place.pose.position.y)
            draw.rectangle([x - 2, y - 2, x + 2, y + 2], fill=(0, 0, 220))
        overlay.resize((overlay.width * 2, overlay.height * 2)).save(out / "map_overlay.png")


def run(node: Scenario, variant: dict) -> dict:
    ready = node.spin_until(lambda: node.truth and node.map and node.status, 120)
    if not ready:
        raise RuntimeError("no ground truth, map or mission status, see launch.log")
    node.wait(8.0)  # Nav2 lifecycle and, in audio mode, the speech models
    if not node.spin_until(lambda: node.text_in.get_subscription_count() > 0, 60):
        raise RuntimeError("the voice nodes are not listening")

    wall_start, sim_start = time.monotonic(), node.now()
    steps = node.run(variant)
    sim_time = node.now() - sim_start
    first_tries = [u for u in node.utterances if u["attempt"] == 1]
    return {
        "passed": all(s["ok"] for s in steps) and not node.collisions,
        "steps_passed": sum(s["ok"] for s in steps),
        "steps_total": len(steps),
        "collisions": node.collisions,
        "voice": {
            "sentences": len(first_tries),
            "understood_first_try": sum(u["understood"] for u in first_tries),
            "utterances": node.utterances,
        },
        "sim_seconds": round(sim_time, 1),
        "real_time_factor": round(sim_time / (time.monotonic() - wall_start), 2),
        "driven_m": round(node.driven, 1),
        "audio_out_samples": node.audio_out,
        "plans": node.plans,
        "places": sorted(node.places),
        "steps": steps,
        "robot_said": node.said,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/scenario"))
    parser.add_argument("--variant", type=int, default=0, choices=range(len(VARIANTS)))
    parser.add_argument("--input", choices=("text", "audio"), default="text")
    parser.add_argument("--no-people", action="store_true")
    parser.add_argument("--quality", choices=("low", "high"), default="low", help="world detail")
    parser.add_argument("--attach", action="store_true", help="use the simulation already running")
    parser.add_argument("--models", type=Path, default=Path("out/models"))
    parser.add_argument(
        "--download-script",
        type=Path,
        default=Path("src/rover_voice/scripts/download_models.py"),
    )
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    variant = VARIANTS[args.variant]

    share = Path(get_package_share_directory("rover_gazebo"))
    layout = layout_lib.load(share / "config/warehouse.yaml")
    user = None
    if args.input == "audio":
        from rover_benchmark.speech import VOICES, User

        user = User(VOICES[variant["voice"]], args.download_script, args.models)

    simulation = log = None
    if not args.attach:
        log = (args.out / "launch.log").open("w")
        simulation = subprocess.Popen(
            [
                "ros2",
                "launch",
                "rover_bringup",
                "rover.launch.py",
                "ground_truth:=true",
                f"seed:={variant['seed']}",
                f"world_quality:={args.quality}",
                f"people:={'false' if args.no_people else 'true'}",
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
    rclpy.init()
    node = None
    try:
        node = Scenario(layout, user)
        report = run(node, variant)
    finally:
        if node:
            node.save_images(args.out)
        if simulation:
            os.killpg(simulation.pid, signal.SIGINT)
            try:
                simulation.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(simulation.pid, signal.SIGKILL)
            log.close()
        rclpy.try_shutdown()

    report = {
        "variant": args.variant,
        "input": args.input,
        "world": args.quality,
        **variant,
        **report,
    }
    if simulation:
        deaths = [
            line.strip()[:200]
            for line in (args.out / "launch.log").read_text(errors="replace").splitlines()
            if "process has died" in line
        ]
        report["crashed_processes"] = deaths
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(
        f"passed={report['passed']} steps={report['steps_passed']}/{report['steps_total']} "
        f"collisions={len(report['collisions'])} rtf={report['real_time_factor']}"
    )
    raise SystemExit(0 if report["passed"] else 1)
