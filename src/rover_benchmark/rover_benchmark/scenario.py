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
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Path as NavPath
from PIL import ImageDraw
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from rover_benchmark import geometry, judge
from rover_benchmark.nav_check import grid_image
from rover_benchmark.sim import (
    Simulation,
    Watcher,
    leave,
    load_layout,
    movers,
    search_timeout,
)
from rover_interfaces.msg import AudioChunk, MissionStatus, PlaceArray, VoiceCommand

# Which areas each variant asks for, and with which voice and sensor noise.
VARIANTS = [
    {"first": "area c", "second": "area a", "seed": 1, "voice": 0},
    {"first": "area b", "second": "area d", "seed": 2, "voice": 1},
    {"first": "area d", "second": "area a", "seed": 3, "voice": 2},
    {"first": "area a", "second": "area c", "seed": 4, "voice": 0},
    {"first": "area c", "second": "charging station", "seed": 5, "voice": 1},
    # The large hall, from the charging area to the far end of the racks and to the docks. Searching
    # may take longer by the floor area. Everything else is judged alike.
    {
        "layout": "warehouse_large",
        "first": "area a",
        "second": "area d",
        "seed": 6,
        "voice": 2,
    },
]
STANDING_DISTANCE = 0.8  # in front of either face of a sign
AREA_RADIUS = 1.0  # the robot has reached an area within this of a standing point
HOME_RADIUS = 0.8
SAVE_TOLERANCE = 0.5

NAVIGATING = MissionStatus.NAVIGATING
EXPLORING = MissionStatus.EXPLORING
ARRIVED = MissionStatus.SUCCEEDED
QUESTION = "did you mean"

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class StepFailed(Exception):
    pass


def answer_to(question: str, action: int, place: str) -> str:
    """What the user says to "Did you mean I should go to ...?": yes only to their own order."""
    ordered = {VoiceCommand.GO_TO: f"to {place}", VoiceCommand.RETURN_HOME: "home"}.get(action)
    meant = question.lower().rstrip("?").partition("i should go ")[2]
    return "yes" if ordered and meant == ordered else "no"


class Scenario(Watcher):
    def __init__(self, layout: dict, user=None):
        super().__init__("scenario", layout)
        self.search_timeout = search_timeout(layout)
        self.user = user
        self.driven_at_speech_end = 0.0
        self.moving_at_say = False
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
        self.create_subscription(MissionStatus, "mission/status", self.on_status, LATCHED)
        self.create_subscription(String, "voice/say", self.on_say, 50)
        self.create_subscription(VoiceCommand, "voice/command", self.commands.append, 10)
        self.create_subscription(PlaceArray, "places", self.on_places, LATCHED)
        self.create_subscription(OccupancyGrid, "map", lambda m: setattr(self, "map", m), LATCHED)
        self.create_subscription(AudioChunk, "voice/audio_out", self.on_audio_out, 200)
        self.create_subscription(NavPath, "plan", self.on_plan, 10)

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

    # -- speaking -------------------------------------------------------------------------------

    def say(self, text: str, action: int, place: str = "", attempts: int = 3) -> float:
        """Says it until understood, as a person would. Returns when the last word was said.

        If the robot asks whether it should go somewhere, the user answers before saying it again.
        """
        print(f"[{self.stamp():7.1f}] user: {text}", flush=True)
        for attempt in range(1, attempts + 1):
            count, said = len(self.commands), len(self.said)
            self.moving_at_say = not self.still()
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
            question = next((t for _, t in self.said[said:] if QUESTION in t.lower()), None)
            if question and self.answer(answer_to(question, action, place), place or "home"):
                return ended
        raise StepFailed(f"never understood {text!r}")

    def answer(self, word: str, place: str) -> bool:
        """Answers the robot's question. True if it was "yes" and the robot set off for `place`."""
        print(f"[{self.stamp():7.1f}] user: {word}", flush=True)
        count, since = len(self.commands), len(self.statuses)
        if self.user:
            self.send_audio(word)
        else:
            self.send_text(word)
        self.spin_until(lambda: len(self.commands) > count, 30)

        def set_off():
            return any(
                s in (NAVIGATING, EXPLORING) and p == place for _, s, p in self.statuses[since:]
            )

        gone = self.spin_until(set_off, 5.0)
        self.wait(0.5)  # for what it says about it
        heard = self.commands[count].transcript if len(self.commands) > count else ""
        self.utterances[-1] |= {"answered": word, "answer_heard": heard, "set_off": gone}
        return gone and word == "yes"

    def send_text(self, text: str) -> float:
        self.driven_at_speech_end = self.driven
        self.text_in.publish(String(data=text))
        return self.now()

    def send_audio(self, text: str) -> float:
        blocks, rate = self.user.chunks(text)
        speech_end = len(blocks) - int(0.8 / 0.1)
        ended = self.now()
        due = self.now()  # simulated: at half speed a sentence would otherwise take half as long
        for index, block in enumerate(blocks):
            message = AudioChunk(sample_rate=rate, last=index == len(blocks) - 1)
            message.header.stamp = self.get_clock().now().to_msg()
            message.samples = array.array("h", block.tobytes())
            self.audio_in.publish(message)
            if index == speech_end:
                ended = self.now()
                self.driven_at_speech_end = self.driven
            due += len(block) / rate
            while self.now() < due:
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

        if not self.spin_until(ended, self.search_timeout):
            raise StepFailed(f"no arrival at {place} within {self.search_timeout:.0f} s")
        if self.status.state != ARRIVED:
            raise StepFailed(f"gave up on {place}: {self.status.detail}")
        self.spin_until(self.still, 5)
        self.wait(2.0)  # for the announcement

    def drift(self, seconds: float) -> float:
        """The farthest the robot gets from where it is now."""
        position, farthest = self.truth, 0.0

        def measure():
            nonlocal farthest
            farthest = max(farthest, math.dist(position[:2], self.truth[:2]))
            return False

        self.spin_until(measure, seconds)
        return farthest

    def heard_since(self, index: int, fragment: str) -> bool:
        return any(fragment in text.lower() for _, text in self.said[index:])

    def moving_towards(self, place: str, distance: float) -> None:
        """Waits until the robot is well under way to (or looking for) `place`."""
        start = self.driven
        if not self.spin_until(
            lambda: self.driven - start > distance and self.speed > 0.15, self.search_timeout / 2
        ):
            raise StepFailed(f"never got under way to {place}")

    # -- steps ----------------------------------------------------------------------------------

    def go_to_unseen(self, place: str) -> dict:
        known = place in self.places
        said, since, start = len(self.said), len(self.statuses), self.driven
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
        # The point of this step is a place the robot has to look for.
        result["ok"] = (
            not known
            and announced
            and explored
            and result["said_arrived"]
            and judge.arrival_passed(self.driven - start, result["error_m"], AREA_RADIUS)
        )
        return result

    def stop_midway(self, place: str) -> dict:
        self.say(f"go to {place}", VoiceCommand.GO_TO, place)
        self.moving_towards(place, 1.5)
        return self.stop_driving()

    def stop_driving(self, watch: float = 5.0) -> dict:
        """Says "stop" and watches for `watch` seconds that the robot stays where it halted."""
        ended = self.say("stop", VoiceCommand.STOP, attempts=5)
        moving = self.moving_at_say
        stopped = self.spin_until(self.still, 10)
        halted = self.still_since if stopped else self.now()
        drift = self.drift(watch)
        return {
            "ok": judge.stop_passed(
                moving,
                stopped,
                halted - self.first_ended,
                drift,
                self.status.state == MissionStatus.IDLE,
            ),
            "moving_when_said": moving,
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
            self.search_timeout / 2,
        )
        if self.status.state in (NAVIGATING, EXPLORING):
            self.say("pause", VoiceCommand.PAUSE)
            stopped = self.spin_until(self.still, 10)
            # As for "stop": counted from the end of the first one said.
            paused = round(max((self.still_since or self.now()) - self.first_ended, 0.0), 2)
            self.wait(3.0)
            if not (stopped and self.status.state == MissionStatus.PAUSED):
                raise StepFailed("did not pause")
            since = len(self.statuses)
            self.say("carry on", VoiceCommand.RESUME)
        self.await_arrival(place, since)
        error = self.area_error(place)
        return {
            "ok": judge.pause_passed(paused)
            and error <= AREA_RADIUS
            and self.heard_since(said, "arrived"),
            "error_m": round(error, 2),
            "pause_reaction_s": paused,
        }

    def remember(self, name: str) -> dict:
        # Saving "here" while still parked at the start would prove nothing.
        if self.home_error() < HOME_RADIUS + judge.MIN_DRIVEN:
            return {"ok": False, "why": "the robot has not been anywhere yet"}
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
        if self.home_error() < HOME_RADIUS + judge.MIN_DRIVEN:
            return {"ok": False, "why": "already at home, nothing to judge"}
        since, said, start = len(self.statuses), len(self.said), self.driven
        self.say("go back home", VoiceCommand.RETURN_HOME)
        self.await_arrival("home", since)
        error = self.home_error()
        return {
            "ok": judge.arrival_passed(self.driven - start, error, HOME_RADIUS)
            and self.heard_since(said, "started"),
            "error_m": round(error, 2),
        }

    def go_to_saved(self, name: str, spot: tuple) -> dict:
        if name not in self.places:
            return {"ok": False, "why": "skipped, the place was never saved"}
        since, start = len(self.statuses), self.driven
        self.say(f"go to the {name}", VoiceCommand.GO_TO, name)
        self.await_arrival(name, since)
        error = math.dist(spot[:2], self.truth[:2])
        ok = judge.arrival_passed(self.driven - start, error, HOME_RADIUS)
        return {"ok": ok, "error_m": round(error, 2)}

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
        return self.run_steps(steps)

    def run_steps(self, steps: list) -> list[dict]:
        results = []
        for name, step in steps:
            print(f"=== {name}", flush=True)
            started, driven = self.now(), self.driven
            self.clearance = (math.inf, "")
            self.person_clearance_moving = math.inf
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
                "speed_when_closest": self.speed_when_closest,
                # To people only, while faster than judge.CAUTIOUS_SPEED.
                "min_person_clearance_moving_m": None
                if math.isinf(self.person_clearance_moving)
                else round(self.person_clearance_moving, 3),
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

    node.watch_sensors()
    wall_start, sim_start = time.monotonic(), node.now()
    steps = node.run(variant)
    sim_time = node.now() - sim_start
    first_tries = [u for u in node.utterances if u["attempt"] == 1]
    return {
        "steps_passed": sum(s["ok"] for s in steps),
        "steps_total": len(steps),
        "collisions": node.collisions,
        "camera": node.sensor_report(),
        "people_observed": node.observed(),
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

    layout_name = variant.get("layout", "warehouse")
    layout = load_layout(layout_name)
    user = None
    if args.input == "audio":
        from rover_benchmark.speech import VOICES, User

        user = User(VOICES[variant["voice"]], args.download_script, args.models)

    simulation = None
    if not args.attach:
        simulation = Simulation(
            args.out / "launch.log",
            f"layout:={layout_name}",
            f"seed:={variant['seed']}",
            f"world_quality:={args.quality}",
            f"people:={'false' if args.no_people else 'true'}",
        )
    rclpy.init()
    node = None
    try:
        node = Scenario(layout, user)
        report = run(node, variant)
        report["crashed_processes"] = simulation.crashed() if simulation else []
    finally:
        if node:
            node.save_images(args.out)
        leave(node)
        if simulation:
            simulation.stop()

    report = {
        "variant": args.variant,
        "input": args.input,
        "world": args.quality,
        **variant,
        **report,
    }
    people = [] if args.no_people else movers(layout)
    report["passed"] = judge.run_passed(
        [s["ok"] for s in report["steps"]],
        report["collisions"],
        report["crashed_processes"],
        judge.missing_people(people, report["people_observed"]),
        report["camera"]["blind"],
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(
        f"passed={report['passed']} steps={report['steps_passed']}/{report['steps_total']} "
        f"collisions={len(report['collisions'])} rtf={report['real_time_factor']}"
    )
    raise SystemExit(0 if report["passed"] else 1)
