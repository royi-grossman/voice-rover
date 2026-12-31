"""Drive along or across the ways that people walk and report how much room the robot leaves them.

    ros2 run rover_benchmark lane_check --seconds 400 --seed 1 --out out/lane_check

Starts the simulation itself. Exploring meets people by chance, so two runs hardly compare; here the
robot and person_1 keep meeting, and the person stops whenever the robot is in the way. With
--way across the robot goes through an aisle and crosses the ways of both people instead. --predict
makes it expect where they walk. The same --seed gives the same sensor noise. Exits 0 only if every
leg arrived, the two met and the robot touched nothing.
"""

import argparse
import json
import statistics
from pathlib import Path

import rclpy

from rover_benchmark import judge
from rover_benchmark.people_watch import PeopleWatch
from rover_benchmark.sim import Simulation, finish, leave, load_layout

# World coordinates (x, y, yaw).
ENDS = {
    "along": [(-5.0, 5.6, 3.14), (6.3, 5.6, 0.0)],  # just short of where person_1 turns round
    "across": [(0.5, -5.8, -1.57), (0.5, 7.0, 1.57)],  # the aisle between rack_2 and rack_3
}
RETRY_DELAY = 2.0  # s after a leg that failed, as the mission waits before it tries again


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/lane_check"))
    parser.add_argument("--seconds", type=float, default=400.0, help="simulated; a leg is finished")
    parser.add_argument("--seed", type=int, default=1, help="odometry and IMU noise")
    parser.add_argument("--way", choices=ENDS, default="along")
    parser.add_argument("--predict", action="store_true", help="with predict_people:=true")
    parser.add_argument(
        "--forget",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="--no-forget: forget_traces:=false",
    )
    args = parser.parse_args()
    ends = ENDS[args.way]
    args.out.mkdir(parents=True, exist_ok=True)

    simulation = Simulation(
        args.out / "launch.log",
        "speech:=false",
        "rosbridge:=false",
        f"seed:={args.seed}",
        f"predict_people:={str(args.predict).lower()}",
        f"forget_traces:={str(args.forget).lower()}",
    )
    rclpy.init()
    node = None
    try:
        node = PeopleWatch(load_layout())
        if not node.spin_until(lambda: node.truth and node.map, 90):
            raise RuntimeError("no ground truth or map after 90 s, see launch.log")
        if node.navigate(*ends[0])["status"] != "succeeded":
            raise RuntimeError("did not get to the start")
        node.watch_sensors()
        node.begin()
        start, driven, legs, side = node.now(), node.driven, [], 1
        while node.now() - start < args.seconds:
            legs.append(node.navigate(*ends[side]))
            # Tells a goal that somebody stands on from a fault of the robot.
            legs[-1]["ended_at"] = [round(v, 2) for v in node.truth]
            legs[-1]["people_at"] = {
                name: [round(v, 2) for v in at] for name, at in node.people.items()
            }
            print(json.dumps(legs[-1]), flush=True)
            if legs[-1]["status"] == "succeeded":
                side = 1 - side
            else:
                again = node.now() + RETRY_DELAY
                node.spin_until(lambda again=again: node.now() > again, 60)
        arrived = [leg["seconds"] for leg in legs if leg["status"] == "succeeded"]
        report = {
            "way": args.way,
            "predict": args.predict,
            "forget": args.forget,
            "seed": args.seed,
            "seconds_per_leg": round(statistics.mean(arrived), 1) if arrived else None,
            "seconds": round(node.now() - start, 1),
            "driven": round(node.driven - driven, 1),
            "goals_sent_again": sum(leg["sent_again"] for leg in legs),
            "legs_failed": sum(leg["status"] != "succeeded" for leg in legs),
            **node.summary(),
            "camera": node.sensor_report(),
            "legs": legs,
            "crashed_processes": simulation.crashed(),
        }
        node.save_images(args.out)
    finally:
        leave(node)
        simulation.stop()

    report["passed"] = judge.run_passed(
        [leg["status"] == "succeeded" for leg in legs] + [report["passes"] > 0],
        report["collisions"],
        report["crashed_processes"],
        [],
        report["camera"]["blind"],
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k not in ("legs", "encounters")}))
    finish(report["passed"])
