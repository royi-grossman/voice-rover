"""Explore the unknown building for a fixed time and report how close the robot comes to people.

    ros2 run rover_benchmark roam_check --seconds 480 --seed 1 --out out/roam_check

Starts the simulation itself. For comparing navigation settings: every run lasts equally long and a
seed gives the same sensor noise, so run each setting with the same few seeds. Every encounter says
who closed in, because a robot that stands still can be walked into. Exits 0 only if the robot
explored all the time (or everything) and touched nothing.
"""

import argparse
import json
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient

from rover_benchmark import judge
from rover_benchmark.people_watch import PeopleWatch
from rover_benchmark.sim import Simulation, leave, load_layout
from rover_interfaces.action import Explore

SAMPLE = 60.0  # s between two entries of the map's progress


class RoamCheck(PeopleWatch):
    def __init__(self, layout: dict):
        super().__init__(layout)
        self.explore = ActionClient(self, Explore, "explore")
        self.area = 0.0
        self.progress = []

    def roam(self, seconds: float) -> dict:
        sending = self.explore.send_goal_async(
            Explore.Goal(),
            feedback_callback=lambda m: setattr(self, "area", m.feedback.explored_area),
        )
        self.spin_until(sending.done, 20)
        if not sending.done() or not sending.result().accepted:
            raise RuntimeError("the explorer refused, see launch.log")
        handle = sending.result()
        result = handle.get_result_async()
        self.begin()
        started, driven = self.now(), self.driven

        def over() -> bool:
            if self.now() - started >= SAMPLE * len(self.progress):
                self.progress.append(round(self.area, 1))
            return result.done() or self.now() - started >= seconds

        self.spin_until(over, seconds * 5)
        lasted, complete = self.now() - started, False
        if result.done():
            done = result.result().status == GoalStatus.STATUS_SUCCEEDED
            complete = done and result.result().result.complete
        else:
            handle.cancel_goal_async()
            self.spin_until(result.done, 10)
        return {
            "seconds": round(lasted, 1),
            "complete": complete,
            "area": round(self.area, 1),
            "area_per_minute": self.progress,
            "driven": round(self.driven - driven, 1),
            **self.summary(),
            "passed": complete or lasted >= seconds,
        }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/roam_check"))
    parser.add_argument("--seconds", type=float, default=480.0, help="simulated")
    parser.add_argument("--seed", type=int, default=1, help="odometry and IMU noise")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    layout = load_layout()
    simulation = Simulation(
        args.out / "launch.log", "speech:=false", "rosbridge:=false", f"seed:={args.seed}"
    )
    rclpy.init()
    node = None
    try:
        node = RoamCheck(layout)
        if not node.spin_until(lambda: node.truth and node.map, 90):
            raise RuntimeError("no ground truth or map after 90 s, see launch.log")
        if not node.explore.wait_for_server(timeout_sec=60):
            raise RuntimeError("the explorer did not come up, see launch.log")
        node.spin_until(lambda: False, 8.0)  # Nav2's lifecycle nodes
        node.watch_sensors()
        report = node.roam(args.seconds)
        report["camera"] = node.sensor_report()
        node.save_images(args.out)
        report["people_not_observed"] = judge.missing_people(
            [p["name"] for p in layout["people"]], node.people
        )
        report["crashed_processes"] = simulation.crashed()
    finally:
        leave(node)
        simulation.stop()

    report["passed"] = judge.run_passed(
        [report["passed"]],
        report["collisions"],
        report["crashed_processes"],
        report["people_not_observed"],
        report["camera"]["blind"],
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({**report, "encounters": report["encounters"][:5]}))
    raise SystemExit(0 if report["passed"] else 1)
