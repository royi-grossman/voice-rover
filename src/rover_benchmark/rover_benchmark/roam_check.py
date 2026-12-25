"""Explore the unknown building for a fixed time and report how close the robot comes to people.

    ros2 run rover_benchmark roam_check --seconds 480 --seed 1 --out out/roam_check

Starts the simulation itself. For comparing navigation settings: every run lasts equally long and a
seed gives the same sensor noise, so run each setting with the same few seeds. Every encounter says
who closed in, because a robot that stands still can be walked into. Exits 0 only if the robot
explored all the time (or everything) and touched nothing.
"""

import argparse
import json
import math
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient

from rover_benchmark import judge
from rover_benchmark.nav_check import NavCheck
from rover_benchmark.sim import Simulation, load_layout
from rover_interfaces.action import Explore

NEARBY = 1.0  # m: closer than this to a person is an encounter
STUCK_RADIUS = 0.3  # m the robot stays within
STUCK_AFTER = 10.0  # s; looking around or replanning takes less
SAMPLE = 60.0  # s between two entries of the map's progress


class RoamCheck(NavCheck):
    def __init__(self, layout: dict):
        super().__init__(layout, [])
        self.explore = ActionClient(self, Explore, "explore")
        self.area = 0.0
        self.progress = []
        self.encounters = []
        self.open = {}  # name: the encounter going on
        self.walked = {}  # name: (t, x, y) of an earlier sighting, for the velocity
        self.velocity = {}
        self.anchor = None  # (t, x, y) where the robot has been since t
        self.stuck = []

    def on_dynamic_poses(self, msg):
        super().on_dynamic_poses(msg)
        now = self.now()
        for name, (x, y) in self.people.items():
            t, before_x, before_y = self.walked.get(name, (now, x, y))
            if now - t >= 0.3:
                self.velocity[name] = ((x - before_x) / (now - t), (y - before_y) / (now - t))
            if name not in self.walked or now - t >= 0.3:
                self.walked[name] = (now, x, y)

    def note_clearance(self, value: float, name: str):
        super().note_clearance(value, name)
        if name not in self.people:
            return
        if value > NEARBY:
            if name in self.open:
                self.encounters.append(self.open.pop(name))
            return
        if name in self.open and self.open[name]["clearance"] <= value:
            return
        x, y, yaw = self.truth
        dx, dy = self.people[name][0] - x, self.people[name][1] - y
        distance = math.hypot(dx, dy) or 1.0
        vx, vy = self.velocity.get(name, (0.0, 0.0))
        ahead = (math.cos(yaw) * dx + math.sin(yaw) * dy) / distance
        self.open[name] = {
            "with": name,
            "t": self.stamp(),
            "clearance": round(value, 3),
            "at": [round(v, 2) for v in self.truth],
            "robot_speed": round(self.speed, 2),
            "robot_closing": round(self.speed * ahead, 2),
            "person_closing": round(-(vx * dx + vy * dy) / distance, 2),
        }

    def watch(self, started: float):
        """Called in between: the map's progress and whether the robot gets anywhere."""
        now, here = self.now(), self.truth[:2]
        if now - started >= SAMPLE * len(self.progress):
            self.progress.append(round(self.area, 1))
        if self.anchor is None or math.dist(self.anchor[1:], here) > STUCK_RADIUS:
            self.release(now)
            self.anchor = (now, *here)

    def release(self, now: float):
        if self.anchor and now - self.anchor[0] > STUCK_AFTER:
            t, x, y = self.anchor
            self.stuck.append(
                {"t": round(t, 1), "seconds": round(now - t, 1), "at": [round(x, 1), round(y, 1)]}
            )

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
        started, driven = self.now(), self.driven

        def over() -> bool:
            self.watch(started)
            return result.done() or self.now() - started >= seconds

        self.spin_until(over, seconds * 5)
        lasted, complete = self.now() - started, False
        self.release(self.now())
        if result.done():
            done = result.result().status == GoalStatus.STATUS_SUCCEEDED
            complete = done and result.result().result.complete
        else:
            handle.cancel_goal_async()
            self.spin_until(result.done, 10)
        self.encounters += self.open.values()
        moving = self.person_clearance_moving
        return {
            "seconds": round(lasted, 1),
            "complete": complete,
            "area": round(self.area, 1),
            "area_per_minute": self.progress,
            "driven": round(self.driven - driven, 1),
            "stuck_seconds": round(sum(s["seconds"] for s in self.stuck), 1),
            "stuck": self.stuck,
            "min_person_clearance_moving_m": round(moving, 3) if math.isfinite(moving) else None,
            "encounters": sorted(self.encounters, key=lambda e: e["clearance"]),
            "collisions": self.collisions,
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
    try:
        node = RoamCheck(layout)
        if not node.spin_until(lambda: node.truth and node.map, 90):
            raise RuntimeError("no ground truth or map after 90 s, see launch.log")
        if not node.explore.wait_for_server(timeout_sec=60):
            raise RuntimeError("the explorer did not come up, see launch.log")
        node.spin_until(lambda: False, 8.0)  # Nav2's lifecycle nodes
        report = node.roam(args.seconds)
        node.save_images(args.out)
        report["people_not_observed"] = judge.missing_people(
            [p["name"] for p in layout["people"]], node.people
        )
        report["crashed_processes"] = simulation.crashed()
    finally:
        simulation.stop()
        rclpy.try_shutdown()

    report["passed"] = judge.run_passed(
        [report["passed"]],
        report["collisions"],
        report["crashed_processes"],
        report["people_not_observed"],
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({**report, "encounters": report["encounters"][:5]}))
    raise SystemExit(0 if report["passed"] else 1)
