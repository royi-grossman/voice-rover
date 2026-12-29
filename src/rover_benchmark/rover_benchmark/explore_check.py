"""Explore a whole hall from nothing and judge the map against ground truth.

    ros2 run rover_benchmark explore_check --layout warehouse_large --out out/explore_check

Starts the simulation itself. Exits 0 only if the explorer says it is done, nothing was touched, and
the map and the places learnt on the way are complete and accurate.
"""

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient

from rover_benchmark import geometry, judge, map_error
from rover_benchmark.nav_check import GOALS, LATCHED
from rover_benchmark.people_watch import PeopleWatch
from rover_benchmark.scenario import AREA_RADIUS, STANDING_DISTANCE
from rover_benchmark.sim import Simulation, leave, load_layout, movers
from rover_interfaces.action import Explore
from rover_interfaces.msg import Place, PlaceArray

MAX_MAP_ERROR = 0.3  # m, for 95 % of the mapped obstacles
MIN_MAPPED = 0.95  # of the floor the robot can reach
# Simulated seconds allowed. The walls to read grow with the floor: 0.6 m per m2 in both halls. The
# explorer needs 2.2 s/m2 in the default hall and 2.75 in the large one, see docs/DESIGN.md; the
# limit is a tenth above that, to notice when exploring gets slower.
SECONDS_PER_SQUARE_METRE = 3.0


class ExploreCheck(PeopleWatch):
    def __init__(self, layout: dict):
        super().__init__(layout, "explore_check")
        self.places = {}
        self.errors = []  # (sim time, localisation error)
        self.create_subscription(PlaceArray, "places", self.on_places, LATCHED)
        self.explore = ActionClient(self, Explore, "explore")
        self.create_timer(1.0, self.sample)

    def on_places(self, msg: PlaceArray):
        self.places = {p.name.lower(): p for p in msg.places if p.source == Place.TAG}

    def sample(self):
        error = self.localisation_error() if self.truth else None
        if error is not None:
            self.errors.append((self.stamp(), round(error, 3)))

    def explore_all(self, timeout: float) -> dict:
        start, wall = self.now(), time.monotonic()
        sending = self.explore.send_goal_async(Explore.Goal())
        self.spin_until(sending.done, 20)
        if not sending.done() or not sending.result().accepted:
            return {"status": "rejected", "complete": False}
        result = sending.result().get_result_async()
        report = wall

        def progress():
            nonlocal report
            if time.monotonic() - report > 30:
                report = time.monotonic()
                error = self.errors[-1][1] if self.errors else None
                print(
                    f"[{self.now() - start:6.0f}] driven {self.driven:.0f} m, localisation error "
                    f"{error} m, places {sorted(self.places)}, contacts {len(self.collisions)}",
                    flush=True,
                )
            return result.done() or self.now() - start > timeout

        self.spin_until(progress, timeout * 10)
        status, complete = "timeout", False
        if result.done():
            done = result.result().status == GoalStatus.STATUS_SUCCEEDED
            status, complete = "succeeded" if done else "failed", result.result().result.complete
        seconds = self.now() - start
        return {
            "status": status,
            "complete": complete,
            "seconds": round(seconds, 1),
            "distance_driven": round(self.driven, 1),
            "real_time_factor": round(seconds / (time.monotonic() - wall), 2),
        }

    def judge_map(self) -> dict:
        info = self.map.info
        data = np.array(self.map.data, dtype=np.int16).reshape(info.height, info.width)
        grid = data, info.resolution, (info.origin.position.x, info.origin.position.y)
        points = map_error.to_world(self.layout["start"], map_error.occupied_points(*grid))
        errors = map_error.wall_errors(points, self.layout)
        return {
            "mean_m": round(float(errors.mean()), 3),
            "p95_m": round(float(np.percentile(errors, 95)), 3),
            "max_m": round(float(errors.max()), 3),
            "floor_mapped": round(map_error.mapped_share(*grid, self.layout), 3),
        }

    def place_errors(self) -> dict:
        """Distance of each place to the nearer true standing point of its sign, None if unseen."""
        result = {}
        for sign in self.layout["signs"]:
            place = self.places.get(sign["name"])
            x, y, yaw = sign["pose"]
            points = [
                geometry.to_map(
                    self.layout["start"],
                    x + side * STANDING_DISTANCE * math.cos(yaw),
                    y + side * STANDING_DISTANCE * math.sin(yaw),
                )[:2]
                for side in (1.0, -1.0)
            ]
            result[sign["name"]] = place and round(
                min(math.dist(p, (place.pose.position.x, place.pose.position.y)) for p in points),
                2,
            )
        return result


def allowed_seconds(layout: dict) -> float:
    return math.prod(layout["size"]) * SECONDS_PER_SQUARE_METRE


def run(node: ExploreCheck, limit: float | None = None) -> dict:
    if not node.spin_until(lambda: node.truth and node.map, 90):
        raise RuntimeError("no ground truth or map after 90 s, see launch.log")
    if not node.client.wait_for_server(timeout_sec=60):
        raise RuntimeError("Nav2 did not come up, see launch.log")
    if not node.explore.wait_for_server(timeout_sec=60):
        raise RuntimeError("the explorer did not come up, see launch.log")
    node.spin_until(lambda: False, 8.0)  # Nav2 lifecycle
    node.watch_sensors()
    node.begin()
    exploration = node.explore_all(limit or allowed_seconds(node.layout))
    exploration["allowed_seconds"] = allowed_seconds(node.layout)
    node.spin_until(lambda: False, 3.0)  # the last map update
    errors = [error for _, error in node.errors] or [math.inf]
    return {
        "exploration": exploration,
        "map_error": node.judge_map(),
        "localisation_error": {"max_m": max(errors), "final_m": errors[-1]},
        "place_errors_m": node.place_errors(),
        "collisions": node.collisions,
        "min_clearance": round(node.clearance[0], 3),
        "closest_to": node.clearance[1],
        # Who came how close, and who of the two moved.
        "closest_passes": node.summary()["encounters"][:5],
        "camera": node.sensor_report(),
        "people_not_observed": judge.missing_people(movers(node.layout), node.observed()),
    }


def checks(report: dict) -> dict:
    """What has to be true besides an undisturbed run."""
    errors = report["place_errors_m"].values()
    return {
        "complete": report["exploration"]["complete"],
        "in_time": report["exploration"].get("seconds", math.inf)
        <= report["exploration"]["allowed_seconds"],
        "map_accurate": report["map_error"]["p95_m"] <= MAX_MAP_ERROR,
        "floor_mapped": report["map_error"]["floor_mapped"] >= MIN_MAPPED,
        "all_places_found": all(error is not None and error <= AREA_RADIUS for error in errors),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/explore_check"))
    parser.add_argument("--layout", choices=GOALS, default="warehouse")
    parser.add_argument("--seed", type=int, default=1, help="odometry and IMU noise")
    parser.add_argument(
        "--limit",
        type=float,
        help="stop after this many simulated seconds, to measure how long a hall takes; "
        "a run longer than the allowed time still does not pass",
    )
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    simulation = Simulation(
        args.out / "launch.log",
        f"layout:={args.layout}",
        f"seed:={args.seed}",
        "speech:=false",
        "rosbridge:=false",
    )
    rclpy.init()
    node = None
    try:
        node = ExploreCheck(load_layout(args.layout))
        report = run(node, args.limit)
        report["crashed_processes"] = simulation.crashed()
    finally:
        if node:
            node.save_images(args.out)
        leave(node)
        simulation.stop()

    report["seed"] = args.seed
    report["checks"] = checks(report)
    report["passed"] = judge.run_passed(
        report["checks"].values(),
        report["collisions"],
        report["crashed_processes"],
        report["people_not_observed"],
        report["camera"]["blind"],
    )
    text = json.dumps(report, indent=2)
    (args.out / "report.json").write_text(text + "\n")
    print(text)
    raise SystemExit(0 if report["passed"] else 1)


if __name__ == "__main__":
    main()
