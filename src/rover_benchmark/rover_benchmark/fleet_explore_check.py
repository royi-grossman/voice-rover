"""Two robots explore a hall nobody knows; judge their common map against ground truth.

    ros2 run rover_benchmark fleet_explore_check --out out/fleet_explore_check

Starts the simulation itself, orders "explore the building" and waits until every robot goes on with
the map they have made together. The time counts from the order until then: longer than for one
robot, whose map is finished when it stops. Exits 0 only if all robots end by themselves, nothing
was touched, no other robot either, and the map and the places are complete and accurate. The map
each robot has made by itself is judged as well, to show where an error comes from; it decides
nothing. With --then-fleet the robots also have to pass fleet_check on this map, in a new
simulation.
"""

import argparse
import json
import math
import shlex
import subprocess
import time
from pathlib import Path
from typing import NoReturn

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from rover_benchmark import check_round, geometry, judge, map_error, spots
from rover_benchmark.explore_check import MIN_MAPPED
from rover_benchmark.fleet_check import LOCALISED, ROBOTS, Robot
from rover_benchmark.scenario import AREA_RADIUS
from rover_benchmark.sim import Simulation, finish, leave, load_layout, movers
from rover_gazebo import layout as layout_lib
from rover_interfaces.msg import MissionStatus
from rover_maps.core import load_grid

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
MAX_MAP_ERROR = 0.12  # m, for 95 % of the mapped obstacles
# m, the longest wall drawn twice. The maps of one robot alone gave 0.3, 0.9 and 1.2 m.
DOUBLE = 2.0
WALL_FACTOR = 10.0  # wall seconds allowed per simulated second
FLEET_MINUTES = 90.0  # for one fleet_check, three times what it takes at a quarter of real time
SPOT = 0.5  # m, the squares by which driving somewhere twice is counted


class Explorers:
    def __init__(self, layout: dict, alive):
        self.layout, self.alive = layout, alive
        self.executor = SingleThreadedExecutor()
        self.robots = {name: Robot(name, layout) for name in ROBOTS}
        for robot in self.robots.values():
            self.executor.add_node(robot)
        self.one, self.two = self.robots.values()
        self.text = self.one.create_publisher(String, "/voice/text_in", 10)
        self.folder, self.ready, self.gap = "", False, math.inf
        self.ended = {}  # robot: (seconds after the order, what it said of itself)
        self.began = set()
        self.spots = {name: {} for name in ROBOTS}  # square: visits
        for kind, topic, callback, qos in (
            (String, "/fleet/saved_map", lambda m: setattr(self, "folder", m.data), LATCHED),
            (Bool, "/fleet/ready", lambda m: setattr(self, "ready", m.data), LATCHED),
            (String, "/voice/say", self.on_say, 50),
        ):
            self.one.create_subscription(kind, topic, callback, qos)

    def on_say(self, msg: String) -> None:
        print(f"[{self.one.stamp():7.1f}] {msg.data}", flush=True)

    def look(self) -> None:
        for name, robot in self.robots.items():
            if not robot.truth:
                return
            spot = tuple(math.floor(v / SPOT) for v in robot.truth[:2])
            if spot != getattr(robot, "spot", None):
                robot.spot = spot
                self.spots[name][spot] = self.spots[name].get(spot, 0) + 1
        a, b = self.one.truth, self.two.truth
        other = layout_lib.Box("robot", *b, 2 * geometry.HALF_LENGTH, 2 * geometry.HALF_WIDTH, 0.3)
        self.gap = min(self.gap, geometry.box_clearance(geometry.footprint_points(*a), other))

    def spin_until(self, ready, seconds: float) -> bool:
        begun, wall = self.one.now(), time.monotonic()
        while not ready():
            self.executor.spin_once(timeout_sec=0.2)
            self.look()
            if not self.alive() or time.monotonic() - wall > 60 + WALL_FACTOR * seconds:
                return False
            if begun <= 0.0:
                begun = self.one.now()
            if self.one.now() - begun > seconds:
                return False
        return True

    def note_ends(self, start: float) -> None:
        for name, robot in self.robots.items():
            state = robot.status.state if robot.status else None
            if state == MissionStatus.EXPLORING:
                self.began.add(name)
                self.ended.pop(name, None)
            elif name in self.began and name not in self.ended and state != MissionStatus.PAUSED:
                self.ended[name] = round(self.one.now() - start, 1), robot.status.detail

    def explore(self, limit: float) -> dict:
        if not self.spin_until(
            lambda: all(r.truth and r.believed and r.status for r in self.robots.values()), 120
        ):
            raise RuntimeError("the robots did not come up, see launch.log")
        self.spin_until(lambda: False, 15.0)  # Nav2 lifecycle
        for robot in self.robots.values():
            robot.watch_sensors()
            robot.driven = 0.0
        self.gap, self.spots = math.inf, {name: {} for name in ROBOTS}
        start, wall = self.one.now(), time.monotonic()
        self.text.publish(String(data="explore the building"))
        shown = 0.0

        def finished():
            nonlocal shown
            self.note_ends(start)
            if time.monotonic() - shown > 60:
                shown = time.monotonic()
                print(
                    f"[{self.one.now() - start:6.0f}] "
                    + "; ".join(
                        f"{n} driven {r.driven:.0f} m, off by {r.error():.2f} m"
                        for n, r in self.robots.items()
                    ),
                    flush=True,
                )
            return self.ready

        finished_in_time = self.spin_until(finished, limit)
        seconds = self.one.now() - start
        self.spin_until(lambda: False, 3.0)
        visited = [set(spots) for spots in self.spots.values()]
        return {
            "status": "succeeded" if finished_in_time else "timeout",
            "seconds": round(seconds, 1),
            "ended": self.ended,
            "distance_driven": {n: round(r.driven, 1) for n, r in self.robots.items()},
            "squares_driven": [len(v) for v in visited],
            "squares_both_drove": len(visited[0] & visited[1]),
            "real_time_factor": round(seconds / (time.monotonic() - wall), 2),
        }


def judge_map(folder: str, layout: dict) -> dict:
    saved = load_grid(Path(folder))
    grid = saved.cells.astype(np.int16), saved.resolution, saved.origin
    points = map_error.to_world(layout["start"], map_error.occupied_points(*grid))
    errors = map_error.wall_errors(points, layout)
    return {
        "mean_m": round(float(errors.mean()), 3),
        "p95_m": round(float(np.percentile(errors, 95)), 3),
        "max_m": round(float(errors.max()), 3),
        "floor_mapped": round(map_error.mapped_share(*grid, layout), 3),
        "longest_double_m": round(map_error.longest_double(points, errors), 2),
    }


def judge_own_maps(folder: str, layout: dict) -> dict:
    """What each robot had by itself before the maps were joined. All in one frame."""
    return {
        name: judge_map(f"{folder}/parts/{name}", layout)
        for name in ROBOTS
        if (Path(folder) / "parts" / name / "map.yaml").exists()
    }


def place_errors(folder: str, layout: dict) -> dict:
    """As in explore_check, for the saved list."""
    places = yaml.safe_load((Path(folder) / "places.yaml").read_text()) or {}
    places = {name.lower(): at for name, at in places.items()}
    result = {}
    for sign in layout["signs"]:
        at = places.get(sign["name"])
        meant = [geometry.to_map(layout["start"], *p)[:2] for p in spots.stops(sign)]
        result[sign["name"]] = at and round(min(math.dist(p, at[:2]) for p in meant), 2)
    return result


def checks(report: dict) -> dict:
    ended = report["exploration"]["ended"]
    places, error = report["place_errors_m"].values(), report["map_error"]
    return {
        "all_ended_by_themselves": len(ended) == len(ROBOTS)
        and all(detail == "explored" for _, detail in ended.values()),
        "all_go_on_with_the_map": report["exploration"]["status"] == "succeeded"
        and all(e <= LOCALISED for e in report["localisation_error_m"].values()),
        "map_accurate": error.get("p95_m", math.inf) <= MAX_MAP_ERROR,
        "no_wall_twice": error.get("longest_double_m", math.inf) < DOUBLE,
        "floor_mapped": error.get("floor_mapped", 0.0) >= MIN_MAPPED,
        "all_places_found": bool(places)
        and all(e is not None and e <= AREA_RADIUS for e in places),
        "robots_kept_apart": report["gap_between_robots_m"] > 0.0,
    }


def fleet_check(folder: str, out: Path) -> dict:
    """The report of fleet_check on the map in `folder`, or why there is none."""
    check_round.run(f"fleet_check --map {shlex.quote(folder)}", out, FLEET_MINUTES)
    written, note = out / "report.json", out / "note.txt"
    return {
        **(json.loads(written.read_text()) if written.exists() else {}),
        "starts": 1 + len(list(out.glob("launch_*.log"))),
        **({"note": note.read_text().strip()} if note.exists() else {}),
    }


def with_fleet_check(report: dict, fleet: dict) -> dict:
    """Both together: it passed only if both did, and the contacts of both count."""
    return {
        **report,
        "checks": {**report["checks"], "fleet_check_on_this_map": fleet.get("passed", False)},
        "collisions": {
            name: found + fleet.get("collisions", {}).get(name, [])
            for name, found in report["collisions"].items()
        },
        "fleet_check": {k: fleet[k] for k in ("passed", "steps", "starts", "note") if k in fleet},
        "passed": report["passed"] and fleet.get("passed", False),
    }


def explore_then_fleet(args: argparse.Namespace) -> NoReturn:
    """Each in a program of its own, and nothing of the first simulation is there any more when the
    second one starts. This program must not use ROS: its shared memory would be in use."""
    out = args.out
    written = out / "report.json"
    written.unlink(missing_ok=True)
    words = ("out", "layout", "seed", "limit")
    options = [part for word in words for part in (f"--{word}", str(getattr(args, word)))]
    subprocess.run(["ros2", "run", "rover_benchmark", "fleet_explore_check", *options], check=False)
    check_round.clean_up()
    if not written.exists():
        finish(False)
    explored = json.loads(written.read_text())
    # If it is stopped on the way, what is written must not say that all has passed.
    written.write_text(json.dumps(with_fleet_check(explored, {})) + "\n")
    saved = out.resolve() / "map"
    fleet = fleet_check(str(saved), out / "fleet") if explored["map_error"] else {}
    report = with_fleet_check(explored, fleet)
    written.write_text(json.dumps(report) + "\n")
    print(json.dumps({"fleet_check": report["fleet_check"], "passed": report["passed"]}, indent=1))
    finish(report["passed"])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/fleet_explore_check"))
    parser.add_argument("--layout", default="warehouse_large")
    parser.add_argument("--seed", type=int, default=1, help="odometry and IMU noise")
    parser.add_argument("--limit", type=float, default=3600.0, help="simulated seconds")
    parser.add_argument("--then-fleet", action="store_true", help="run fleet_check on the map")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    if args.then_fleet:
        explore_then_fleet(args)
    folder = args.out.resolve() / "map"

    layout = load_layout(args.layout)
    fleet = Path(get_package_share_directory("rover_fleet")) / "config/fleet.yaml"
    # The common map begins where the first robot starts.
    layout["start"] = yaml.safe_load(fleet.read_text())[args.layout][next(iter(ROBOTS))]
    simulation = Simulation(
        args.out / "launch.log",
        f"layout:={args.layout}",
        f"seed:={args.seed}",
        "map:=none",
        f"save_as:={folder}",
        "keep_parts:=true",
        launch=("rover_fleet", "fleet.launch.py"),
    )
    rclpy.init()
    check = None
    try:
        check = Explorers(layout, simulation.alive)
        exploration = check.explore(args.limit)
        crashed = simulation.crashed()
        cameras = {name: robot.sensor_report() for name, robot in check.robots.items()}
        missing = judge.missing_people(movers(layout), check.one.observed())
    finally:
        leave(*(check.robots.values() if check else ()))
        simulation.stop()
    robots = check.robots
    report = {
        "seed": args.seed,
        "exploration": exploration,
        "real_time_factor": exploration["real_time_factor"],
        "map_error": judge_map(check.folder, layout) if check.folder else {},
        "own_maps": judge_own_maps(check.folder, layout) if check.folder else {},
        "place_errors_m": place_errors(check.folder, layout) if check.folder else {},
        "localisation_error_m": {n: round(r.error(), 3) for n, r in robots.items()},
        "gap_between_robots_m": round(check.gap, 2),
        "collisions": {n: r.collisions for n, r in robots.items()},
        "min_clearance": {n: [round(r.clearance[0], 3), r.clearance[1]] for n, r in robots.items()},
        "crashed_processes": crashed,
        "camera": cameras,
        "people_not_observed": missing,
        "track": {n: [[round(v, 2) for v in p[:2]] for p in r.track] for n, r in robots.items()},
    }
    report["checks"] = checks(report)
    report["passed"] = judge.run_passed(
        report["checks"].values(),
        [c for collisions in report["collisions"].values() for c in collisions],
        crashed,
        missing,
        any(camera["blind"] for camera in cameras.values()),
    )
    (args.out / "report.json").write_text(json.dumps(report) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "track"}, indent=1))
    finish(report["passed"])


if __name__ == "__main__":
    main()
