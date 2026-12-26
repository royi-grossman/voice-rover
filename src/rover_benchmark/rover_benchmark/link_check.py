"""Kills one link of the chain from the planner to the wheels while the robot drives.

    ros2 run rover_benchmark link_check --kill collision_monitor --out out/link_check

Judged by ground truth: how far the robot still rolls. Exits 0 only if it stands within MAX_ROLLED
and touches nothing.
"""

import argparse
import json
import math
import subprocess
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from rover_benchmark.sim import Simulation, Watcher, leave, load_layout

LINKS = {
    "controller_server": "nav2_controller/controller_server",
    "velocity_smoother": "nav2_velocity_smoother/velocity_smoother",
    "collision_monitor": "nav2_collision_monitor/collision_monitor",
}
FAST = 0.4  # m/s before the link is cut
WATCHED = 10.0  # simulated seconds afterwards
MAX_ROLLED = 1.0  # m


class LinkCheck(Watcher):
    def __init__(self, layout: dict):
        super().__init__("link_check", layout)
        self.said: list[str] = []
        self.wheels = 0.0  # m/s, last command of the collision monitor
        self.order = self.create_publisher(String, "voice/text_in", 10)
        self.create_subscription(String, "voice/say", lambda m: self.said.append(m.data), 10)
        self.create_subscription(Twist, "cmd_vel", self.on_wheels, 10)

    def on_wheels(self, msg: Twist) -> None:
        self.wheels = round(msg.linear.x, 2)

    def spin_until(self, condition, wall_timeout: float) -> bool:
        deadline = time.monotonic() + wall_timeout
        while not condition():
            if time.monotonic() > deadline:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def get_going(self) -> bool:
        """Explores until the robot has been fast for a second."""
        if not self.spin_until(lambda: self.truth and self.count_publishers("cmd_vel_nav") > 2, 90):
            return False
        since = None

        def fast() -> bool:
            nonlocal since
            if self.speed < FAST:
                since = None
            elif since is None:
                since = self.now()
            return since is not None and self.now() - since > 1.0

        for _ in range(6):  # until Nav2 is active the explorer refuses
            self.order.publish(String(data="explore"))
            if self.spin_until(fast, 40):
                return True
        return False

    def cut(self, link: str) -> dict:
        speed, start, begin = self.speed, self.truth, self.now()
        driven, moved = self.driven, 0.0
        self.said.clear()
        self.collisions.clear()
        subprocess.run(["pkill", "-KILL", "-f", LINKS[link]], check=True)
        trace = []  # simulated and wall seconds since the cut, speed, last command
        cut = time.monotonic()
        while self.now() - begin < WATCHED:
            rclpy.spin_once(self, timeout_sec=0.05)
            row = [round(self.now() - begin, 2), round(time.monotonic() - cut, 2)]
            if not trace or row[0] - trace[-1][0] >= 0.1:
                trace.append([*row, round(self.speed, 2), self.wheels])
            if not self.still():
                moved = self.now() - begin
        return {
            "killed": link,
            "speed": round(speed, 2),
            "rolled": round(self.driven - driven, 2),
            "straight": round(math.dist(self.truth[:2], start[:2]), 2),
            "seconds_until_still": round(moved, 2) if self.still() else None,
            "collisions": self.collisions,
            "said": self.said,
            "trace": trace,
        }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kill", choices=LINKS, default="collision_monitor")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--out", type=Path, default=Path("out/link_check"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    simulation = Simulation(args.out / "launch.log", "people:=false", f"seed:={args.seed}")
    node = None
    report = {"killed": args.kill, "error": "the robot never drove"}
    try:
        rclpy.init()
        node = LinkCheck(load_layout())
        if node.get_going():
            report = node.cut(args.kill)
    finally:
        leave(node)
        simulation.stop()
    stopped = report.get("seconds_until_still") is not None
    report["passed"] = stopped and report["rolled"] <= MAX_ROLLED and not report["collisions"]
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    report.pop("trace", None)
    print(json.dumps(report, indent=2))
    raise SystemExit(0 if report["passed"] else 1)


if __name__ == "__main__":
    main()
