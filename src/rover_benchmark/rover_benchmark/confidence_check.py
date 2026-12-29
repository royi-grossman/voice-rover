"""Does the robot know when it is lost? Exploring, then shoved without being told.

    ros2 run rover_benchmark confidence_check --seed 1 --out out/confidence_check

Counts doubts while the true position error is small (false alarms), then turns or moves the robot
and takes the time until it doubts, and its true speed while it does. Ground truth judges only.
"""

import argparse
import json
import math
import subprocess
import time
from pathlib import Path

import rclpy
import rclpy.node
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformException, TransformListener

from rover_benchmark.sim import Simulation, finish, leave, load_layout

SHOVES = ((0.0, 25.0), (0.5, 0.0), (0.0, -20.0), (1.0, 15.0))  # m back, degrees


class Check(rclpy.node.Node):
    def __init__(self):
        super().__init__(
            "confidence_check", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        start = load_layout()["start"]
        self.offset = (start["x"], start["y"])  # the map begins where the robot did
        self.truth = None
        self.speed = 0.0
        self.said: list[str] = []
        self.values: list[float] = []
        self.order = self.create_publisher(String, "voice/text_in", 10)
        self.create_subscription(Odometry, "ground_truth/odom", self.on_truth, 10)
        self.create_subscription(String, "voice/say", lambda m: self.said.append(m.data), 10)
        self.create_subscription(
            Float32, "localization/confidence", lambda m: self.values.append(m.data), 10
        )
        self.tf = Buffer()
        TransformListener(self.tf, self)

    def on_truth(self, msg):
        self.truth = msg.pose.pose
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

    def spin(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not (until and until()):
            rclpy.spin_once(self, timeout_sec=0.05)

    def error(self):
        try:
            at = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform
        except TransformException:
            return None
        p = self.truth.position
        return math.hypot(
            at.translation.x - (p.x - self.offset[0]), at.translation.y - (p.y - self.offset[1])
        )

    def shove(self, back, degrees):
        p, q = self.truth.position, self.truth.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)
        x, y = p.x - back * math.cos(yaw), p.y - back * math.sin(yaw)
        yaw += math.radians(degrees)
        subprocess.run(
            ["gz", "service", "-s", "/world/warehouse/set_pose", "--reqtype", "gz.msgs.Pose",
             "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req",
             f"name: 'rover' position: {{x: {x}, y: {y}, z: 0.02}} "
             f"orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}"],
            capture_output=True, check=True,
        )  # fmt: skip


def unsure_now(said) -> bool:
    spoken = [s for s in said if s.startswith(("I'm not sure where I am", "The map fits again"))]
    return bool(spoken) and spoken[-1].startswith("I'm not sure")


def doubts(said):
    return sum(s.startswith("I'm not sure where I am") for s in said)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--out", type=Path, default=Path("out/confidence_check"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    simulation = Simulation(args.out / "launch.log", f"seed:={args.seed}")
    node = None
    try:
        rclpy.init()
        node = Check()
        node.spin(120.0, lambda: node.truth and node.count_publishers("localization/confidence"))
        node.spin(20.0)
        node.order.publish(String(data="explore"))
        errors = []
        for _ in range(48):
            node.spin(5.0)
            errors.append(node.error())
        known = [e for e in errors if e is not None]
        print(f"exploring: {doubts(node.said)} doubts, errors up to {max(known):.3f} m", flush=True)
        report = {
            "exploring": {
                "seconds": 240,
                "largest_error_m": round(max(known), 3),
                "doubts": doubts(node.said),
                "lowest_fit": round(min(node.values), 2),
            },
            "shoves": [],
        }
        for back, degrees in SHOVES:
            node.order.publish(String(data="explore"))
            node.spin(12.0)
            already = unsure_now(node.said)
            node.said.clear()
            node.shove(back, degrees)
            began = time.monotonic()
            node.spin(25.0, lambda: doubts(node.said) > 0)
            noticed = doubts(node.said) > 0
            row = {"back_m": back, "turned_deg": degrees, "unsure_before": already}
            row["doubted"] = noticed
            if noticed:
                row["after_s"] = round(time.monotonic() - began, 1)
                node.spin(1.5)  # the smoother slows down, not at once
                fastest = 0.0
                until = time.monotonic() + 6.0
                while time.monotonic() < until and "The map fits again." not in node.said:
                    node.spin(0.1)
                    fastest = max(fastest, node.speed)
                row["fastest_while_unsure"] = round(fastest, 2)
            node.spin(45.0, lambda: "The map fits again." in node.said)
            row["unsure_after"] = unsure_now(node.said) or (already and not node.said)
            row["map_fits_again"] = "The map fits again." in node.said
            row["error_at_the_end_m"] = round(node.error(), 2)
            report["shoves"].append(row)
            print(row, flush=True)
        (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))
    finally:
        leave(node)
        simulation.stop()
    finish(True)
