"""How fast the simulator runs with so many robots and boxes, and which programs take the time.

    ros2 run rover_benchmark load_check --robots 2 --boxes 50 --out out/load

It only measures: there is no limit to pass or fail. The boxes stand in the piles the robot itself
would build, before one sign of the large hall. Every robot drives to and fro between two places of
its own, in lanes that do not cross: the traffic rules are made for two robots. Nobody else walks
about, so that every run is the same. From when all are at their first place, 120 simulated seconds
are measured.

Computers differ: the same check ran at 0.24 to 0.60 of real time on those of GitHub. So one robot
without boxes is measured first, on the same computer, and what counts is the ratio of the two.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import re
import subprocess
import time
from collections import Counter
from pathlib import Path
from typing import NoReturn

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from rover_benchmark import check_round, geometry, pile_check, processes, spots
from rover_benchmark.sim import Simulation, finish, heading, leave, load_layout
from rover_gazebo import layout as layout_lib
from rover_interfaces.msg import MissionStatus
from rover_interfaces.srv import SavePlace

HALL = "warehouse_large"
SIGN = "area e"  # the piles stand before it, in sight of the lanes of the first two robots
SPOKEN = ("one", "two", "three", "four")
LANES = {  # two places for each robot: (x, y, yaw) in the world
    "robot_1": {"west end": (-6.0, -1.5, 0.0), "east end": (6.0, -1.5, math.pi)},
    "robot_2": {"west side": (-6.0, 0.2, 0.0), "east side": (6.0, 0.2, math.pi)},
    "robot_3": {"south side": (-7.0, -7.5, math.pi), "south end": (-12.5, -7.5, 0.0)},
    "robot_4": {"dock side": (14.4, -4.5, math.pi / 2), "dock end": (14.4, 3.5, -math.pi / 2)},
}
SECONDS = 120.0  # simulated, that are measured
COMING_UP = 300.0  # simulated seconds, at most, until every robot is at its first place
STUCK = 300.0  # seconds on the wall without the simulated clock moving: it will not go on
STANDS = 5.0  # m: who drives less while it is measured does not count as driving
ASK_AGAIN = 10.0  # s after which an order that reached nobody is given again
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ENDED = (MissionStatus.SUCCEEDED, MissionStatus.FAILED)
TROUBLE = {  # what the programs complain about in the log
    "late_transforms": r"xtrapolation|[Tt]ransform data too old|[Tt]ransform timeout|"
    r"[Cc]ould not (?:get|transform)|[Uu]nable to transform|Timed out waiting for transform",
    "aborted_paths": r"\[controller_server\]: .*(?:Aborting handle|Failed to make progress)|"
    r"\[follow_path\].*Aborting handle",
    "missed_control_rate": r"Control loop missed its desired rate",
    "no_plan": r"\[planner_server\]: .*(?:[Ff]ailed to (?:create|generate)|Aborting handle)",
}


def boxes_in_piles(layout: dict, number: int, arm: dict) -> list[dict]:
    """The boxes of the layout file, each in the slot the plan has for it."""
    if not number:
        return []
    slots = spots.planned(arm, [0] * number)
    square = spots.square(next(s for s in layout["signs"] if s["name"] == SIGN))
    items = pile_check.stock(layout, pile_check.colours(slots), arm)
    for item, slot in zip(items, slots, strict=True):
        item["pose"] = [*map(float, (*square.out(slot.x, slot.y), slot.z, square.yaw))]
    return items


def solid(items: list[dict]) -> list[layout_lib.Box]:
    return [
        layout_lib.Box(i["name"], *i["pose"][:2], i["pose"][3], *i["size"][:2], i["size"][2])
        for i in items
    ]


def troubles(text: str) -> dict[str, int]:
    return {name: len(re.findall(pattern, text)) for name, pattern in TROUBLE.items()}


def nearest_thing(track: list[tuple], things: list) -> tuple[float, str]:
    """The smallest distance between the body of a robot and what stands there, and what it was."""
    least = math.inf, ""
    for _, x, y, yaw in track:
        points = None
        for thing in things:
            if thing.distance(x, y) < min(least[0], 1.0) + 0.4:  # 0.4: half the robot's diagonal
                points = geometry.footprint_points(x, y, yaw) if points is None else points
                least = min(least, (geometry.box_clearance(points, thing), thing.name))
    return least


def at(track: list[tuple], t: float) -> tuple | None:
    """Where a robot was at this time, the nearest sample."""
    i = bisect.bisect_left(track, (t,))
    near = track[max(i - 1, 0) : i + 1]
    return min(near, key=lambda sample: abs(sample[0] - t)) if near else None


def least_gap(tracks: dict[str, list[tuple]]) -> float | None:
    """The smallest distance between the bodies of two robots."""
    least, names = math.inf, list(tracks)
    for i, one in enumerate(names):
        for other in names[i + 1 :]:
            for t, x, y, yaw in tracks[one]:
                there = at(tracks[other], t)
                if there and math.dist((x, y), there[1:3]) < least + 0.8:
                    box = layout_lib.Box(
                        other, *there[1:], 2 * geometry.HALF_LENGTH, 2 * geometry.HALF_WIDTH, 0.3
                    )
                    points = geometry.footprint_points(x, y, yaw)
                    least = min(least, geometry.box_clearance(points, box))
    return round(least, 2) if math.isfinite(least) else None


class Driver:
    """One robot on its lane, what it says of itself and where it really is."""

    def __init__(self, name: str, node: Node):
        self.name, self.node = name, node
        self.places = list(LANES[name])
        self.goal, self.asked = "", -math.inf
        self.status: MissionStatus | None = None
        self.track: list[tuple] = []  # t, x, y, yaw
        self.believed: list[tuple] = []  # t, x, y and how old that was when it came
        self.ended: list[tuple[bool, str]] = []  # the drives: arrived or not, where to
        node.create_subscription(Odometry, f"/{name}/ground_truth/odom", self.on_truth, 20)
        node.create_subscription(PoseStamped, f"/{name}/place_on_map", self.on_place, 10)
        node.create_subscription(MissionStatus, f"/{name}/mission/status", self.on_status, LATCHED)

    def on_truth(self, msg: Odometry) -> None:
        p, stamp = msg.pose.pose.position, msg.header.stamp
        yaw = heading(msg.pose.pose.orientation)
        self.track.append((stamp.sec + stamp.nanosec * 1e-9, p.x, p.y, yaw))

    def on_place(self, msg: PoseStamped) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.position
        self.believed.append((t, p.x, p.y, self.node.get_clock().now().nanoseconds * 1e-9 - t))

    def on_status(self, msg: MissionStatus) -> None:
        self.status = msg
        if self.goal and msg.state in ENDED and msg.place.lower() == self.goal:
            self.ended.append((msg.state == MissionStatus.SUCCEEDED, self.goal))
            self.goal = ""

    def other_end(self) -> str:
        here = self.ended[-1][1] if self.ended else self.places[-1]
        return next(place for place in self.places if place != here)

    def errors(self, start: dict) -> list[float]:
        """How far it was from where it believed to be."""
        result = []
        for t, x, y, _ in self.believed:
            if truth := at(self.track, t):
                result.append(math.dist(geometry.to_world(start, x, y), truth[1:3]))
        return result


class Load:
    def __init__(self, robots: int, layout: dict, alive):
        self.alive, self.start = alive, layout["start"]
        self.node = Node("load_check", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.robots = {name: Driver(name, self.node) for name in list(LANES)[:robots]}
        self.text = self.node.create_publisher(String, "/voice/text_in", 10)
        self.ready = False
        self.node.create_subscription(
            Bool, "/fleet/ready", lambda m: setattr(self, "ready", m.data), LATCHED
        )

    def now(self) -> float:
        return self.node.get_clock().now().nanoseconds * 1e-9

    def until(self, condition, seconds: float, deadline: float) -> bool:
        """`seconds` are simulated, `deadline` is a time on the clock on the wall."""
        begun = last = self.now()
        moved = time.monotonic()
        while not condition():
            if not self.alive():
                raise SystemExit("the simulation has ended, see launch.log")
            now, wall = self.now(), time.monotonic()
            if now > last:
                last, moved = now, wall
            if now - begun > seconds or wall > min(deadline, moved + STUCK):
                return False
            self.executor.spin_once(timeout_sec=0.05)
        return True

    def save_places(self, deadline: float) -> bool:
        """Each robot learns the two ends of its lane."""
        for robot in self.robots.values():
            client = self.node.create_client(SavePlace, f"/{robot.name}/places/save")
            for name, pose in LANES[robot.name].items():
                x, y, yaw = geometry.to_map(self.start, *pose)
                request = SavePlace.Request(name=name, use_current_pose=False)
                request.pose.position.x, request.pose.position.y = x, y
                request.pose.orientation.z = math.sin(yaw / 2)
                request.pose.orientation.w = math.cos(yaw / 2)
                if not self.until(client.service_is_ready, 60.0, deadline):
                    return False
                future = client.call_async(request)
                if not self.until(future.done, 20.0, deadline) or not future.result().success:
                    return False
        return True

    def keep_driving(self) -> None:
        """Whoever has arrived, or has given up, goes to the other end of its lane."""
        for number, robot in zip(SPOKEN, self.robots.values(), strict=False):
            if not robot.goal:
                robot.goal, robot.asked = robot.other_end(), -math.inf
            heard = robot.status and robot.status.place.lower() == robot.goal
            if not heard and self.now() - robot.asked > ASK_AGAIN:
                self.text.publish(String(data=f"robot {number}, go to the {robot.goal}"))
                robot.asked = self.now()

    def come_up(self, deadline: float) -> str:
        """Until every robot is at its first place. Returns what did not work, or nothing."""
        if not self.until(
            lambda: self.now() > 0.0, math.inf, min(deadline, time.monotonic() + 300)
        ):
            return "the simulator told no time"
        if not self.until(lambda: self.ready, COMING_UP, deadline):
            return "not every robot found itself on the map"
        if not self.save_places(deadline):
            return "the places could not be saved"

        def late() -> list[str]:
            return [n for n, r in self.robots.items() if not any(ok for ok, _ in r.ended)]

        def all_there() -> bool:
            self.keep_driving()
            return not late()

        if not self.until(all_there, COMING_UP, deadline):
            return f"{', '.join(late())} did not get to a first place"
        return ""

    def drive(self, seconds: float, deadline: float) -> None:
        def go_on() -> bool:
            self.keep_driving()
            return False

        self.until(go_on, seconds, deadline)

    def forget(self) -> None:
        """What was before the time that is measured does not count."""
        for robot in self.robots.values():
            robot.track, robot.believed, robot.ended = [], [], robot.ended[-1:]


def driving(robot: Driver, start: dict, things: list) -> dict:
    """How well one robot drove while it was measured."""
    path = [sample[1:3] for sample in robot.track]
    ages, errors = [b[3] for b in robot.believed], robot.errors(start)
    gap, thing = nearest_thing(robot.track[::2], things)
    return {
        "driven_m": round(sum(math.dist(a, b) for a, b in zip(path, path[1:], strict=False)), 1),
        "arrived": sum(ok for ok, _ in robot.ended[1:]),
        "gave_up": sum(not ok for ok, _ in robot.ended[1:]),
        # How old the newest position on the map was, and how wrong: late transforms show here.
        "position_age_s": [round(float(np.percentile(ages, p)), 2) for p in (50, 95, 100)]
        if ages
        else None,
        "position_error_m": [round(float(np.percentile(errors, p)), 3) for p in (50, 95, 100)]
        if errors
        else None,
        "nearest_m": [round(gap, 2), thing] if thing else None,
    }


def stood_still(drives: dict[str, dict]) -> str:
    short = {name: d["driven_m"] for name, d in drives.items() if d["driven_m"] < STANDS}
    return ", ".join(f"{name} drove only {metres} m" for name, metres in short.items())


def gazebo_parts(pid: int, before: dict, after: dict, simulated: float) -> dict[str, float]:
    """Processor seconds of Gazebo for each simulated second, by what its threads do.

    The first thread steps the world: that is the physics. Mesa draws in threads of its own, for the
    cameras and the lidars, and they have a name. One without a name gives them their work; it is
    the busiest of the others, as a look at the call stacks has shown. The rest copies and sends.
    """
    used = {t: now - before.get(t, ("", 0))[1] for t, (_, now) in after.items()}
    draws = [t for t, (name, _) in after.items() if name.startswith("llvmpipe")]
    others = [t for t in used if t not in draws and t != pid]
    director = max(others, key=used.get, default=None)
    parts = {
        "physics": used.get(pid, 0),
        "sensor pictures": sum(used[t] for t in draws) + used.get(director, 0),
        "the rest": sum(used[t] for t in others if t != director),
    }
    return {name: round(t / processes.TICKS / simulated, 3) for name, t in parts.items()}


def by_program(usage: Counter, simulated: float) -> dict[str, dict[str, float]]:
    """{robot: {program: processor seconds for each simulated second}}, the largest first."""
    result = {}
    for (program, robot), seconds in usage.most_common():
        if (value := seconds / simulated) >= 0.002:
            result.setdefault(robot, {})[program] = round(value, 3)
    return dict(sorted(result.items()))


def measure(args: argparse.Namespace) -> NoReturn:
    """One simulation."""
    out = args.out
    arm = spots.parameters("rover_arm", "arm.yaml")
    layout = load_layout(HALL)
    items = boxes_in_piles(layout, args.boxes, arm)
    layout["items"], layout["stations"] = items, []
    # Under its own name: the robots and the saved map are found by that.
    layout_file = (out / f"{HALL}.yaml").resolve()
    layout_file.write_text(yaml.safe_dump(layout))
    begun = time.monotonic()
    simulation = Simulation(
        out / "launch.log",
        f"layout:={layout_file}",
        f"robots:={args.robots}",
        f"boxes:={str(bool(items)).lower()}",
        "people:=false",
        *([f"savings:={' '.join(args.savings)}"] if args.savings else []),  # empty is refused
        "seed:=1",
        launch=("rover_fleet", "fleet.launch.py"),
    )
    session = simulation.process.pid
    report = {"robots": args.robots, "boxes": args.boxes, "savings": args.savings}
    report["computer"] = processes.machine()
    rclpy.init()
    load = None
    try:
        load = Load(args.robots, layout, simulation.alive)
        problem = load.come_up(begun + 60 * args.minutes_up)
        report["problem"] = problem
        report["came_up_after_s"] = [round(load.now()), round(time.monotonic() - begun)]
        if not problem:
            load.forget()
            said = simulation.path.stat().st_size
            names = processes.of_session(session)
            # Its launcher has the same name, and hardly any threads.
            gazebo = max(
                (pid for pid, (program, _) in names.items() if program == processes.GAZEBO),
                key=lambda pid: len(processes.threads(pid)),
            )
            threads = processes.threads(gazebo)
            usage, own = processes.Usage(session), time.process_time()
            wall, sim = time.monotonic(), load.now()
            load.drive(args.seconds, wall + 60 * args.minutes)
            simulated, seconds = load.now() - sim, time.monotonic() - wall
            used, own = usage.seconds(), time.process_time() - own
            inside = gazebo_parts(gazebo, threads, processes.threads(gazebo), simulated)
            taken = processes.memory(session)
            with simulation.path.open("rb") as log:
                log.seek(said)
                text = log.read().decode(errors="replace")
            things = [*layout_lib.all_boxes(layout), *layout_lib.sign_boxes(layout), *solid(items)]
            drives = {n: driving(r, load.start, things) for n, r in load.robots.items()}
            report["problem"] = "; ".join(filter(None, (problem, stood_still(drives))))
            report |= {
                "simulated_s": round(simulated, 1),
                "real_time_factor": round(simulated / seconds, 3),
                "cores_busy": round((sum(used.values()) + own) / seconds, 2),
                # All processor times are for one simulated second: so many cores it would take to
                # keep up with real time.
                "cores_for_real_time": round(sum(used.values()) / simulated, 2),
                "by_program": by_program(used, simulated),
                "gazebo_parts": inside,
                "this_check": round(own / simulated, 3),
                "memory_mb": {
                    "all": round(sum(taken.values())),
                    "gazebo": round(taken[processes.GAZEBO, processes.SHARED]),
                    "each_robot": {
                        name: round(sum(mb for (_, of), mb in taken.items() if of == name))
                        for name in load.robots
                    },
                },
                "programs": len(names),
                "log": troubles(text),
                "driving": drives,
                "least_gap_between_robots_m": least_gap(
                    {n: r.track for n, r in load.robots.items()}
                ),
                "collisions": {
                    name: [drive["nearest_m"]]
                    if drive["nearest_m"] and drive["nearest_m"][0] <= 0.0
                    else []
                    for name, drive in drives.items()
                },
            }
        report["crashed_processes"] = simulation.crashed()
    finally:
        leave(load and load.node)
        simulation.stop()
    (out / "report.json").write_text(json.dumps(report, indent=1) + "\n")
    finish(True)


def kinds(report: dict) -> dict[str, float]:
    """The programs of all robots together, as the mean for one of them."""
    total = Counter()
    for robot, programs in report["by_program"].items():
        if robot != processes.SHARED:
            total.update(programs)
    return {name: value / report["robots"] for name, value in total.most_common()}


def summary(alone: dict, loaded: dict) -> str:
    """Short enough to be pasted into a message."""

    def row(name: str, value) -> str:
        cells = []
        for report in (alone, loaded):
            try:
                cells.append(str(value(report)))
            except (KeyError, TypeError, ValueError, ZeroDivisionError):
                cells.append("")
        return f"| {name} | {' | '.join(cells)} |"

    def shared(report: dict) -> float:
        programs = report["by_program"].get(processes.SHARED, {})
        return round(sum(v for n, v in programs.items() if n != processes.GAZEBO), 2)

    def robot(report: dict) -> float:
        return round(sum(kinds(report).values()), 2)

    def drives(report: dict, key: str) -> str:
        return " / ".join(str(d[key]) for d in report["driving"].values())

    def parts(report: dict) -> str:
        return ", ".join(f"{name} {value:.2f}" for name, value in report["gazebo_parts"].items())

    def head(report: dict) -> str:
        robots = report.get("robots", "?")
        word = "robot" if robots == 1 else "robots"
        return ", ".join(
            [f"{robots} {word}", f"{report.get('boxes', '?')} boxes", *report.get("savings", [])]
        )

    lines = [
        f"| | {head(alone)} | {head(loaded)} |",
        "|---|---|---|",
        row("Share of real time", lambda r: r["real_time_factor"]),
        row("Seconds measured", lambda r: r["simulated_s"]),
        row("Cores busy", lambda r: f"{r['cores_busy']} of {r['computer']['cores']}"),
        row("Cores for real time", lambda r: r["cores_for_real_time"]),
        row("- Gazebo", lambda r: round(r["by_program"]["shared"]["gazebo"], 2)),
        row("-- of that", parts),
        row("- each robot, mean", robot),
        row("- shared programs", shared),
        row("Memory, Gazebo, each robot (MB)", lambda r: f"{r['memory_mb']['all']}, "
            f"{r['memory_mb']['gazebo']}, {max(r['memory_mb']['each_robot'].values())}"),
        row("Late transforms / aborted / no plan / control late",
            lambda r: " / ".join(str(r["log"][k]) for k in
            ("late_transforms", "aborted_paths", "no_plan", "missed_control_rate"))),
        row("Metres driven", lambda r: drives(r, "driven_m")),
        row("Arrived", lambda r: drives(r, "arrived")),
        row("Gave up", lambda r: drives(r, "gave_up")),
        row("Age of position, 50, 95, 100 % (s)", lambda r: drives(r, "position_age_s")),
        row("Nearest thing (m)", lambda r: drives(r, "nearest_m")),
        row("Up after (simulated, real s)", lambda r: r["came_up_after_s"]),
        row("Problem", lambda r: r["problem"]),
        row("Failed first start", lambda r: r["first_start"]),
        row("Crashed", lambda r: len(r["crashed_processes"])),
    ]  # fmt: skip
    if "by_program" in loaded:
        largest = [f"{name} {value:.3f}" for name, value in [*kinds(loaded).items()][:14]]
        lines += ["", f"Each robot, cores for real time: {', '.join(largest)}"]
    computer = loaded.get("computer") or alone.get("computer") or {}
    lines += [f"Computer: {computer.get('processor')}, {computer.get('memory_gb')} GB"]
    return "\n".join(lines) + "\n"


def one(command: list[str], written: Path) -> dict:
    """The report of one case. If it does not come up it is started once more: now and then the
    simulator misses the description of a robot, which is sent once, and waits for it for ever."""
    failed = ""
    for _ in range(2):
        written.unlink(missing_ok=True)
        check_round.clean_up()
        subprocess.run(command, check=False)
        check_round.clean_up()
        report = json.loads(written.read_text()) if written.exists() else {}
        if failed:
            report["first_start"] = failed
        if report.get("driving"):
            break
        failed = report.get("problem") or "no report"
    return report


def both(args: argparse.Namespace) -> NoReturn:
    """First one robot without boxes, or with savings the same case without them, then what is asked
    for, each in a program of its own. This one must not use ROS: its shared memory would be in use
    when that of the first is removed."""
    reports = []
    before = (args.robots, args.boxes) if args.savings else (1, 0)
    for folder, robots, boxes, savings in (
        (args.out / "alone", *before, []),
        (args.out, args.robots, args.boxes, args.savings),
    ):
        folder.mkdir(parents=True, exist_ok=True)
        words = ("seconds", "minutes", "minutes_up")
        options = [
            part for w in words for part in (f"--{w.replace('_', '-')}", str(getattr(args, w)))
        ]
        command = [
            "ros2", "run", "rover_benchmark", "load_check", "--single", *options,
            "--robots", str(robots), "--boxes", str(boxes), "--out", str(folder),
            "--savings", *savings,
        ]  # fmt: skip
        reports.append(one(command, folder / "report.json"))
    alone, loaded = reports
    asked = {"robots": args.robots, "boxes": args.boxes, "savings": args.savings}
    loaded = {**asked, **loaded, "alone": alone}
    if alone.get("real_time_factor") and loaded.get("real_time_factor"):
        loaded["of_the_first"] = round(loaded["real_time_factor"] / alone["real_time_factor"], 2)
    text = summary({"robots": before[0], "boxes": before[1], **alone}, loaded)
    text += f"Speed, the second to the first: {loaded.get('of_the_first', 'not measured')}\n"
    (args.out / "summary.md").write_text(text)
    (args.out / "report.json").write_text(json.dumps(loaded, indent=1) + "\n")
    print(text, flush=True)
    finish("real_time_factor" in loaded)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/load_check"))
    parser.add_argument("--robots", type=int, default=2, choices=range(1, len(LANES) + 1))
    parser.add_argument("--boxes", type=int, default=0)
    parser.add_argument("--seconds", type=float, default=SECONDS, help="simulated, to measure")
    parser.add_argument("--minutes", type=float, default=50.0, help="at most, to measure")
    parser.add_argument("--minutes-up", type=float, default=60.0, help="at most, to come up")
    parser.add_argument("--savings", nargs="*", default=[], help="see fleet.launch.py")
    parser.add_argument("--single", action="store_true", help="without the first one to compare")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    (measure if args.single else both)(args)


if __name__ == "__main__":
    main()
