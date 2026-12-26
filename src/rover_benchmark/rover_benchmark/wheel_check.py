"""The wheels alone, judged against ground truth: do they do what cmd_vel says, and stop without it?

    ros2 run rover_benchmark wheel_check --out out/wheel_check

Starts only the simulator and the base, no navigation, and publishes on cmd_vel itself.
"""

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from rover_benchmark.sim import STILL, Simulation, Watcher, leave, load_layout

RATE = 20.0  # Hz, as the velocity smoother
# Forward speed, turn rate and seconds of each stretch. Each starts and ends at rest.
STRETCHES = {
    "straight": (0.5, 0.0, 5.0),
    "turn": (0.0, 1.0, 6.0),
    "curve": (0.4, 0.6, 6.0),
    "back": (-0.15, 0.0, 5.0),
}
MAX_SPEED_ERROR = 0.05  # share of what was asked for
# In the simulator the wheels touch the floor with their inner edges, 0.37 m apart, not 0.41: the
# robot turns 11 % faster than its wheels say. The gyroscope corrects that for the estimator.
MAX_TURN_ERROR = 0.13
MAX_ODOMETRY_ERROR = 0.03  # share of the way, encoders against truth, before the added errors
MAX_STREAM_ERROR = 0.02  # share of the way
MAX_CREEP = 0.01  # m from where the robot was put, before the first command: the map starts there
MAX_SILENT = 1.2  # s from the last command to standing still


class WheelCheck(Watcher):
    def __init__(self, layout: dict):
        super().__init__("wheel_check", layout)
        self.wheels = None
        self.stream = []  # time and speed of every odometry message
        self.commands = self.create_publisher(Twist, "cmd_vel", 1)
        self.create_subscription(Odometry, "sim/wheel_odometry", self.on_wheels, 10)

    def on_wheels(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.wheels = (p.x, p.y, 2 * math.atan2(q.z, q.w))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.stream.append((stamp, msg.twist.twist.linear.x))

    def spin_for(self, seconds: float, each=lambda: None) -> None:
        end = self.now() + seconds
        while self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            each()

    def drive(self, v: float, w: float, seconds: float, samples: list | None = None) -> None:
        command, began, sent = Twist(), self.now(), -1.0
        command.linear.x, command.angular.z = float(v), float(w)
        while (t := self.now()) - began < seconds:
            if t - sent >= 1 / RATE:
                self.commands.publish(command)
                sent = t
            rclpy.spin_once(self, timeout_sec=0.01)
            if samples is not None:
                samples.append((self.now() - began, self.speed, self.turn))

    def stretch(self, v: float, w: float, seconds: float) -> dict:
        truth, wheels, driven, samples = self.truth, self.wheels, self.driven, []
        self.drive(v, w, seconds, samples)
        self.drive(0.0, 0.0, 1.5)
        steady = [s for s in samples if s[0] > seconds / 2]
        speed = sum(s[1] for s in steady) / len(steady)
        turn = sum(s[2] for s in steady) / len(steady)
        rise = next((s[0] for s in samples if s[1] >= 0.9 * abs(v) and s[2] >= 0.9 * abs(w)), None)
        far = [math.dist(a[:2], b[:2]) for a, b in ((truth, self.truth), (wheels, self.wheels))]
        turned = [
            math.remainder(b[2] - a[2], math.tau)
            for a, b in ((truth, self.truth), (wheels, self.wheels))
        ]
        way = max(self.driven - driven, abs(w) * seconds * 0.2, 0.1)
        error = abs(far[0] - far[1]) + 0.2 * abs(math.remainder(turned[0] - turned[1], math.tau))
        return {
            "ok": abs(speed - abs(v)) <= MAX_SPEED_ERROR * max(abs(v), 0.4)
            and abs(turn - abs(w)) <= MAX_TURN_ERROR * max(abs(w), 0.4)
            and error / way <= (MAX_TURN_ERROR if w else MAX_ODOMETRY_ERROR),
            "speed": round(speed, 3),
            "turn_rate": round(turn, 3),
            "to_90_percent_s": None if rise is None else round(rise, 2),
            "odometry_error_share": round(error / way, 4),
        }

    def unsteady(self) -> dict:
        """The speed in the messages, which is what the estimator uses, while it changes all the time.

        Position and end speed can be right although this one is not.
        """
        self.stream.clear()
        start = self.driven
        for _ in range(5):
            self.drive(0.5, 0.0, 0.8)
            self.drive(0.1, 0.0, 0.8)
        self.drive(0.0, 0.0, 1.5)
        pairs = zip(self.stream, self.stream[1:], strict=False)
        way = sum(v * (t - before) for (before, _), (t, v) in pairs)
        share = way / (self.driven - start) - 1
        return {"ok": abs(share) <= MAX_STREAM_ERROR, "way_from_speed_error_share": round(share, 4)}

    def silence(self) -> dict:
        """The commands end while the robot drives, as when a program dies."""
        self.drive(0.5, 0.0, 2.5)
        ended, start = self.now(), self.truth
        while self.now() - ended < 4.0 and not self.speed < STILL:
            rclpy.spin_once(self, timeout_sec=0.02)
        took = self.now() - ended
        stopped = self.speed < STILL
        way = math.dist(start[:2], self.truth[:2])
        self.drive(0.0, 0.0, 1.5)
        return {
            "ok": stopped and took <= MAX_SILENT,
            "stopped": stopped,
            "after_s": round(took, 2),
            "way_m": round(way, 2),
        }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/wheel_check"))
    parser.add_argument("--arm", action="store_true", help="with the arm on the robot")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    simulation = Simulation(
        args.out / "launch.log",
        "people:=false",
        f"arm:={'true' if args.arm else 'false'}",
        launch=("rover_gazebo", "sim.launch.py"),
    )
    rclpy.init()
    node = None
    try:
        node = WheelCheck(load_layout())
        deadline = time.monotonic() + 120
        while not (node.truth and node.wheels and node.commands.get_subscription_count()):
            if time.monotonic() > deadline:
                raise RuntimeError("the robot did not come up, see launch.log")
            rclpy.spin_once(node, timeout_sec=0.1)
        node.spin_for(3.0)
        x, y, yaw = (node.layout["start"][k] for k in ("x", "y", "yaw"))
        crept = math.dist((x, y), node.truth[:2])
        turned = math.degrees(math.remainder(node.truth[2] - yaw, math.tau))
        steps = {name: node.stretch(*values) for name, values in STRETCHES.items()}
        steps["unsteady"] = node.unsteady()
        steps["silence"] = node.silence()
        steps["start"] = {
            "ok": crept <= MAX_CREEP and abs(turned) <= 0.5,
            "crept_m": round(crept, 4),
            "turned_deg": round(turned, 3),
        }
        report = {
            "steps": steps,
            "collisions": node.collisions,
            "crashed_processes": simulation.crashed(),
        }
    finally:
        simulation.stop()
        leave(node)
    report["passed"] = (
        all(step["ok"] for step in steps.values())
        and not report["collisions"]
        and not report["crashed_processes"]
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    raise SystemExit(0 if report["passed"] else 1)
