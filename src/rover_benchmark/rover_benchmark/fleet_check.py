"""Two robots in the large hall, typed or spoken orders, judged against ground truth.

    ros2 run rover_benchmark fleet_check --out out/fleet_check

Starts the simulation itself. Steps: both robots find themselves on the map; both are sent into the
same narrow aisle from opposite ends at the same moment, where one has to wait until the other has
left; an order for "a robot" goes to the one with the shorter way; they meet head-on in the open;
"stop" stops both; each is sent to where the other one stands, in another aisle; one stays in the
aisle while the other one wants past it, and then into it. Exits 0 only if every step succeeds, no
robot touches anything, the other one included, and they are never both in the aisle.
"""

import argparse
import array
import json
import math
import time
from functools import partial
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from rover_benchmark import geometry
from rover_benchmark.sim import Simulation, Watcher, finish, leave, load_layout
from rover_gazebo import layout as layout_lib
from rover_interfaces.msg import AudioChunk, MissionStatus, VoiceCommand
from rover_interfaces.srv import SavePlace

ROBOTS = {"robot_1": "robot one", "robot_2": "robot two"}
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
WALL_FACTOR = 5.0  # wall seconds allowed per simulated second
LOCALISED = 0.3  # m between where a robot is and where it believes it is
HEAD_START = 4.0  # s that the robot named with --first gets
ARRIVED = 0.6  # m from the goal
PASSING_GAP = 0.3  # m between two robots that pass each other in the open
STOP_TIME = 1.5  # s from the order until both stand
# The aisle between racks 1 and 2, 1.8 m wide, two places in it, more near its ends and in the open:
# (x, y, yaw) in the world. The corners lie beside the way in: nobody waits on the other one's
# goal. The ways from end to side cross in the middle.
AISLE = (-5.0, 2.6, -3.2, 8.0)  # x and y from, x and y to
PLACES = {
    "south gate": (-4.1, 0.2, math.pi / 2),
    "north gate": (-4.6, 9.9, -math.pi / 2),
    "lower shelf": (-4.1, 4.6, math.pi / 2),
    "upper shelf": (-4.1, 6.4, -math.pi / 2),
    "south corner": (-2.0, 1.0, 0.0),
    "north corner": (-2.2, 10.4, 0.0),
    "bulk shelf": (-11.1, 2.95, 0.0),  # in the aisle between bulk_2 and bulk_4, 1.7 m wide
    "west end": (-6.0, -1.5, 0.0),
    "east end": (6.0, -1.5, math.pi),
    "west side": (-6.0, 0.2, math.pi),
    "east side": (6.0, 0.2, 0.0),
}


class Robot(Watcher):
    """One robot with what it says of itself and where it really is."""

    def __init__(self, name: str, layout: dict):
        super().__init__(f"watch_{name}", layout, namespace=name)
        self.name, self.start = name, layout["start"]
        self.believed = None
        self.status = None
        self.create_subscription(PoseStamped, "place_on_map", self.on_place, 10)
        self.create_subscription(MissionStatus, "mission/status", self.on_status, LATCHED)

    def on_place(self, msg: PoseStamped) -> None:
        self.believed = (msg.pose.position.x, msg.pose.position.y)

    def on_status(self, msg: MissionStatus) -> None:
        self.status = msg

    def error(self) -> float:
        """How far the robot is from where it believes it is."""
        if not (self.believed and self.truth):
            return math.inf
        return math.dist(geometry.to_world(self.start, *self.believed), self.truth[:2])

    def busy(self) -> bool:
        return self.status and self.status.state in (
            MissionStatus.NAVIGATING,
            MissionStatus.EXPLORING,
        )

    def in_aisle(self) -> bool:
        x, y, _ = self.truth
        return AISLE[0] < x < AISLE[2] and AISLE[1] < y < AISLE[3]


class StepFailed(Exception):
    pass


class FleetCheck:
    def __init__(self, layout: dict, passes: int, leader: str | None, user, alive):
        self.alive = alive  # says whether the simulation still runs
        self.passes, self.leader, self.user = passes, leader, user
        self.orders = []  # what reached the robots: (robot, action, place)
        self.utterances = []
        self.executor = SingleThreadedExecutor()
        self.robots = {name: Robot(name, layout) for name in ROBOTS}
        self.one, self.two = self.robots.values()
        for robot in self.robots.values():
            self.executor.add_node(robot)
        self.start = layout["start"]
        self.text = self.one.create_publisher(String, "/voice/text_in", 10)
        self.audio = self.one.create_publisher(AudioChunk, "/voice/audio_in", 200)
        for name in (*ROBOTS, ""):
            topic = f"/{name}/voice/command" if name else "/voice/command"
            self.one.create_subscription(VoiceCommand, topic, partial(self.on_order, name), 10)
        self.one.create_subscription(
            String, "/voice/transcript", lambda m: setattr(self, "transcript", m.data), 10
        )
        self.transcript = ""
        self.ready = False
        self.one.create_subscription(
            Bool, "/fleet/ready", lambda m: setattr(self, "ready", m.data), LATCHED
        )
        self.said = []
        self.one.create_subscription(String, "/voice/say", self.on_say, 50)
        self.gap = math.inf  # between the two bodies, the smallest of the step
        self.together = 0.0  # simulated seconds with both in the aisle
        self.touched = False
        self.first, self.second = ROBOTS  # in the aisle
        self.seen_at = None
        self.track = []

    def on_say(self, msg: String) -> None:
        self.said.append((self.one.stamp(), msg.data))
        print(f"[{self.one.stamp():7.1f}] {msg.data}", flush=True)

    def look(self) -> None:
        a, b = self.one.truth, self.two.truth
        now = self.one.now()
        if not (a and b) or now == self.seen_at:
            return
        other = layout_lib.Box("robot", *b, 2 * geometry.HALF_LENGTH, 2 * geometry.HALF_WIDTH, 0.3)
        gap = geometry.box_clearance(geometry.footprint_points(*a), other)
        self.gap = min(self.gap, gap)
        self.touched = self.touched or gap == 0.0
        if self.seen_at is not None and self.one.in_aisle() and self.two.in_aisle():
            self.together += now - self.seen_at
        self.seen_at = now
        if not self.track or now - self.track[-1][0] > 0.5:
            self.track.append([round(now, 2), *[round(v, 3) for v in (*a, *b)]])

    def until(self, condition, seconds: float) -> bool:
        start, wall = self.one.now(), time.monotonic() + seconds * WALL_FACTOR
        while not condition():
            if not self.alive():
                raise SystemExit("the simulation has ended, see launch.log")
            if self.one.now() - start > seconds or time.monotonic() > wall:
                return False
            self.executor.spin_once(timeout_sec=0.05)
            self.look()
        return True

    def on_order(self, robot: str, msg: VoiceCommand) -> None:
        self.orders.append((robot, msg.action, msg.place.lower()))

    def say(self, text: str, robot: str = "", place: str = "") -> None:
        """Gives an order, and when it is spoken repeats it until it has been understood, as a
        person would. `robot` and `place` are whom it must reach; no place means stop."""
        action = VoiceCommand.GO_TO if place else VoiceCommand.STOP
        for attempt in range(1, 4):
            print(f"[{self.one.stamp():7.1f}] user: {text}", flush=True)
            if not self.user:
                self.text.publish(String(data=text))
                return
            since, self.transcript = len(self.orders), ""
            self.speak(text)

            def arrived(since=since) -> bool:
                return any(
                    a == action and p == place and (not robot or r == robot)
                    for r, a, p in self.orders[since:]
                )

            understood = self.until(arrived, 8)
            self.utterances.append(
                {
                    "said": text,
                    "heard": self.transcript,
                    "understood": understood,
                    "attempt": attempt,
                }
            )
            if understood:
                return
            print(f"[{self.one.stamp():7.1f}] not understood: {self.transcript!r}", flush=True)
        raise StepFailed(f"never understood {text!r}")

    def speak(self, text: str) -> None:
        blocks, rate = self.user.chunks(text)
        due = time.monotonic()
        for index, block in enumerate(blocks):
            message = AudioChunk(sample_rate=rate, last=index == len(blocks) - 1)
            message.header.stamp = self.one.get_clock().now().to_msg()
            message.samples = array.array("h", block.tobytes())
            self.audio.publish(message)
            due += len(block) / rate
            while time.monotonic() < due:
                self.executor.spin_once(timeout_sec=0.01)
                self.look()

    def send(self, robot: str, place: str) -> None:
        self.say(f"{ROBOTS[robot]}, go to the {place}", robot, place)

    def heard(self, since: int, *fragments: str) -> bool:
        return any(all(f in t.lower() for f in fragments) for _, t in self.said[since:])

    def save(self, robot: Robot, name: str, pose) -> None:
        client = robot.create_client(SavePlace, "places/save")
        if not self.until(client.service_is_ready, 60):
            raise StepFailed("no place registry")
        x, y, yaw = geometry.to_map(self.start, *pose)
        request = SavePlace.Request(name=name, use_current_pose=False)
        request.pose.position.x, request.pose.position.y = x, y
        request.pose.orientation.z, request.pose.orientation.w = (
            math.sin(yaw / 2),
            math.cos(yaw / 2),
        )
        future = client.call_async(request)
        if not (self.until(future.done, 20) and future.result().success):
            raise StepFailed(f"could not save {name}")

    def arrive(self, goals: dict[str, str], seconds: float) -> dict:
        """Waits until every robot of `goals` stands at its place."""

        def off(name: str) -> float:
            return round(math.dist(self.robots[name].truth[:2], PLACES[goals[name]][:2]), 2)

        def ended(name: str) -> bool:
            status = self.robots[name].status
            same = status.place.lower() == goals[name]
            return same and status.state in (MissionStatus.SUCCEEDED, MissionStatus.FAILED)

        def failed(name: str) -> bool:
            return self.robots[name].status.state == MissionStatus.FAILED

        if not self.until(lambda: all(ended(name) for name in goals), seconds):
            raise StepFailed(f"not there after {seconds:.0f} s")
        if gave_up := [name for name in goals if failed(name)]:
            raise StepFailed(f"{', '.join(gave_up)} gave up")
        self.until(lambda: False, 1.0)
        off = {name: off(name) for name in goals}
        return {"ok": all(e <= ARRIVED for e in off.values()), "off_target_m": off}

    # -- steps ----------------------------------------------------------------------------------

    def find_themselves(self) -> dict:
        def there() -> bool:
            return self.ready and all(r.error() < LOCALISED for r in self.robots.values())

        found = self.until(there, 240)
        self.until(lambda: False, 3.0)
        errors = {name: round(r.error(), 3) for name, r in self.robots.items()}
        for robot in self.robots.values():
            for name, pose in PLACES.items():
                self.save(robot, name, pose)
        return {"ok": found and max(errors.values()) < LOCALISED, "error_m": errors}

    def to_the_gates(self) -> dict:
        self.send("robot_1", "south gate")
        self.until(self.one.busy, 10)
        self.send("robot_2", "north gate")
        return self.arrive({"robot_1": "south gate", "robot_2": "north gate"}, 240)

    def one_at_a_time(self) -> dict:
        """Both into the aisle. The first one in is sent away again, then the other may go in."""
        together, since = self.together, len(self.said)
        shelf = {"robot_1": "lower shelf", "robot_2": "upper shelf"}
        for robot in sorted(ROBOTS, key=lambda name: name != self.leader):
            self.send(robot, shelf[robot])
            if robot == self.leader:
                self.until(lambda: False, HEAD_START)
        waiting = {}

        def one_waits() -> bool:
            waiting.update({n: "waiting for" in (r.status.detail if r.status else "")
                            for n, r in self.robots.items()})  # fmt: skip
            return any(waiting.values())

        if not self.until(one_waits, 60):
            raise StepFailed("nobody waited")
        self.first, self.second = sorted(self.robots, key=waiting.get)
        inside = self.arrive({self.first: shelf[self.first]}, 90)
        self.until(lambda: False, 5.0)
        outside = not self.robots[self.second].in_aisle()
        self.send(self.first, self.corner(self.first))
        away = self.arrive({self.first: self.corner(self.first)}, 90)
        then = self.arrive({self.second: shelf[self.second]}, 120)
        return {
            "ok": inside["ok"]
            and away["ok"]
            and then["ok"]
            and outside
            and self.together == together,
            "first": self.first,
            "off_target_m": {**inside["off_target_m"], **then["off_target_m"]},
            "waited": self.heard(since, "waiting for robot"),
            "both_in_aisle_s": round(self.together - together, 1),
        }

    @staticmethod
    def corner(robot: str) -> str:
        """The one on the side this robot comes from."""
        return "south corner" if robot == "robot_1" else "north corner"

    def nearest_goes(self) -> dict:
        """The first robot is back in its corner, the second still in the aisle."""
        gate = self.corner(self.first).replace("corner", "gate")
        self.say(f"send a robot to the {gate}", place=gate)
        if not self.until(lambda: self.one.busy() or self.two.busy(), 20):
            raise StepFailed("nobody set off")
        went = [name for name, robot in self.robots.items() if robot.busy()]
        result = self.arrive({self.first: gate}, 120)
        return {**result, "went": went, "ok": result["ok"] and went == [self.first]}

    def pass_each_other(self) -> dict:
        """12 m apart in the open, each to where the other one comes from, several times."""
        self.send("robot_1", "west end")
        self.send("robot_2", "east end")
        self.arrive({"robot_1": "west end", "robot_2": "east end"}, 180)
        smallest, gaps, there = self.gap, [], True
        for n in range(self.passes):
            goals = {"robot_1": "east side", "robot_2": "west side"}
            if n % 2:
                goals = {"robot_1": "west end", "robot_2": "east end"}
            self.gap = math.inf
            for name, place in goals.items():
                self.send(name, place)
            there = self.arrive(goals, 120)["ok"] and there
            gaps.append(round(self.gap, 2))
        self.gap = min(self.gap, smallest, *gaps)
        return {"ok": there and min(gaps) >= PASSING_GAP, "passed_at_m": gaps}

    def stop_both(self) -> dict:
        self.send(self.first, self.corner(self.first))
        self.send(self.second, self.corner(self.second))
        moving = self.until(lambda: self.one.speed > 0.2 and self.two.speed > 0.2, 40)
        self.say("stop")
        said = self.one.now()
        stood = self.until(lambda: self.one.still() and self.two.still(), 10)
        times = {
            name: round(max((robot.still_since or math.inf) - said, 0.0), 2)
            for name, robot in self.robots.items()
        }
        places = [r.truth[:2] for r in self.robots.values()]
        self.until(lambda: False, 5.0)
        crept = max(
            math.dist(p, r.truth[:2]) for p, r in zip(places, self.robots.values(), strict=True)
        )
        return {
            "ok": moving and stood and max(times.values()) <= STOP_TIME and crept < 0.05,
            "stood_after_s": times,
            "crept_m": round(crept, 3),
        }

    def swap_aisles(self) -> dict:
        """Each stands in an aisle and wants into the other one's."""
        self.send("robot_1", "lower shelf")
        self.send("robot_2", "bulk shelf")
        self.arrive({"robot_1": "lower shelf", "robot_2": "bulk shelf"}, 240)
        since = len(self.said)
        self.send("robot_1", "bulk shelf")
        self.send("robot_2", "lower shelf")
        result = self.arrive({"robot_1": "bulk shelf", "robot_2": "lower shelf"}, 240)
        return {**result, "waited": self.heard(since, "waiting for robot")}

    def somebody_stands_there(self) -> dict:
        """Robot one stays in the aisle. Robot two wants to the far side, then to a place in it."""
        self.send("robot_2", "north gate")
        self.arrive({"robot_2": "north gate"}, 240)
        self.send("robot_1", "lower shelf")
        self.arrive({"robot_1": "lower shelf"}, 240)
        self.send("robot_2", "south corner")
        way_round = self.arrive({"robot_2": "south corner"}, 240)
        since, begun = len(self.said), self.one.now()
        self.send("robot_2", "upper shelf")
        self.until(self.two.busy, 5)

        def gave_up() -> bool:
            return self.two.status.state == MissionStatus.FAILED

        politely = self.until(gave_up, 240)
        self.until(lambda: False, 1.0)
        politely = politely and self.heard(since, "robot two", "can't get to")
        said_so = self.heard(since, "standing in the aisle")
        return {
            "ok": way_round["ok"] and said_so and politely and not self.two.in_aisle(),
            **{k: v for k, v in way_round.items() if k != "ok"},
            "said_so": said_so,
            "gave_up_after_s": round(self.one.now() - begun, 1),
        }

    def run(self, wanted: list[int]) -> list[dict]:
        if not self.until(lambda: all(r.status and r.truth for r in self.robots.values()), 120):
            silent = [n for n, r in self.robots.items() if not (r.status and r.truth)]
            why = f"nothing heard of {', '.join(silent)}, see launch.log"
            return [{"step": "both come up", "ok": False, "why": why}]
        results = []
        steps = (
            ("both find themselves on the map", self.find_themselves),
            ("each to its gate", self.to_the_gates),
            ("one at a time in the narrow aisle", self.one_at_a_time),
            ("the nearest robot goes", self.nearest_goes),
            ("past each other in the open", self.pass_each_other),
            ("stop stops both", self.stop_both),
            ("each wants the other one's aisle", self.swap_aisles),
            ("somebody stands in the aisle", self.somebody_stands_there),
        )
        for name, step in (steps[n - 1] for n in wanted):
            print(f"=== {name}", flush=True)
            self.gap, begun = math.inf, self.one.now()
            try:
                result = step()
            except StepFailed as failure:
                result = {"ok": False, "why": str(failure)}
            result = {
                "step": name,
                **result,
                "seconds": round(self.one.now() - begun, 1),
                "gap_between_robots_m": round(self.gap, 2),
            }
            results.append(result)
            print(json.dumps(result), flush=True)
        return results


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/fleet_check"))
    parser.add_argument("--map", default="", help="a saved map, or its path, not ours")
    parser.add_argument(
        "--first", choices=ROBOTS, help="is sent into the aisle before the other one"
    )
    parser.add_argument("--input", choices=("text", "audio"), default="text")
    parser.add_argument("--models", type=Path, default=Path("out/models"))
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--no-people", action="store_true")
    parser.add_argument("--quality", choices=("low", "high"), default="low")
    parser.add_argument("--passes", type=int, default=3, help="of each other in the open")
    parser.add_argument("--steps", type=int, nargs="+", default=[1, 2, 3, 4, 5, 6, 7, 8])
    parser.add_argument(
        "--look-ahead", type=float, default=2.0, help="m before an aisle to ask for it"
    )
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    user = None
    if args.input == "audio":
        from rover_benchmark.speech import VOICES, User

        user = User(VOICES[0], Path("src/rover_voice/scripts/download_models.py"), args.models)

    simulation = Simulation(
        args.out / "launch.log",
        *([f"map:={args.map}"] if args.map else []),
        f"seed:={args.seed}",
        f"look_ahead:={args.look_ahead}",
        f"speech:={str(args.input == 'audio').lower()}",
        f"world_quality:={args.quality}",
        f"people:={'false' if args.no_people else 'true'}",
        launch=("rover_fleet", "fleet.launch.py"),
    )
    rclpy.init()
    check = None
    wall = time.monotonic()
    try:
        check = FleetCheck(
            load_layout("warehouse_large"), args.passes, args.first, user, simulation.alive
        )
        steps = check.run(args.steps)
        crashed, simulated = simulation.crashed(), check.one.now()
        wall_seconds = time.monotonic() - wall
    finally:
        leave(*(check.robots.values() if check else ()))
        simulation.stop()
    collisions = {name: robot.collisions for name, robot in check.robots.items()}
    report = {
        "seed": args.seed,
        "people": not args.no_people,
        "steps": steps,
        "robots_touched": check.touched,
        "both_in_aisle_s": round(check.together, 1),  # of the whole run
        "collisions": collisions,
        "crashed_processes": crashed,
        "driven_m": {name: round(r.driven, 1) for name, r in check.robots.items()},
        "real_time_factor": round(simulated / wall_seconds, 2),
        "input": args.input,
        "look_ahead_m": args.look_ahead,
        "sent_first": args.first,
        "utterances": check.utterances,
        "said": check.said,
        "track": check.track,
    }
    report["passed"] = (
        all(s["ok"] for s in steps)
        and not check.touched
        and check.together == 0.0
        and not any(collisions.values())
        and not crashed
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=1) + "\n")
    passed = sum(s["ok"] for s in steps)
    print(f"passed={report['passed']} steps={passed}/{len(steps)} touched={check.touched}")
    finish(report["passed"])


if __name__ == "__main__":
    main()
