"""The same trip as spoken and "in the best order", with the distance driven by ground truth.

    ros2 run rover_benchmark order_check --seed 1 --out out/order_check

Four places are saved for the test at open spots near the start; the robot drives the trip, goes
home, and drives it again with the order left to it.
"""

import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import rclpy.node
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from rover_benchmark.sim import Simulation, finish, leave
from rover_interfaces.msg import MissionStatus
from rover_interfaces.srv import SavePlace

# In the map, which begins where the robot was switched on.
SPOTS = {"area A": (8.0, 0.5), "area B": (1.5, 7.0), "area C": (8.0, 9.0), "area D": (3.0, 1.5)}
TRIP = "area B, area A, area C and area D"


class Check(rclpy.node.Node):
    def __init__(self):
        sim_time = Parameter("use_sim_time", value=True)
        super().__init__("order_check", parameter_overrides=[sim_time])
        self.driven = 0.0
        self.route: list[tuple[float, float]] = []
        self.at = None
        self.state = None
        self.said: list[str] = []
        self.order = self.create_publisher(String, "voice/text_in", 10)
        self.save = self.create_client(SavePlace, "places/save")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, "ground_truth/odom", self.on_truth, 10)
        self.create_subscription(MissionStatus, "mission/status", self.on_status, latched)
        self.create_subscription(String, "voice/say", self.on_say, 10)

    def on_truth(self, msg):
        p = msg.pose.pose.position
        if self.at:
            self.driven += math.dist(self.at, (p.x, p.y))
        self.at = (p.x, p.y)
        self.route.append(self.at)

    def on_status(self, msg):
        self.state = msg.state

    def on_say(self, msg):
        self.said.append(msg.data)

    def spin(self, seconds, until=None) -> bool:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if until and until():
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return False

    def trip(self, words: str) -> dict:
        self.said.clear()
        self.driven = 0.0
        self.route = []
        began = self.get_clock().now()
        self.state = None
        self.order.publish(String(data=words))
        self.spin(20.0, lambda: self.state == MissionStatus.NAVIGATING)
        self.spin(600.0, lambda: self.state in (MissionStatus.SUCCEEDED, MissionStatus.FAILED))
        return {
            "said_to_robot": words,
            "driven_m": round(self.driven, 1),
            "seconds": round((self.get_clock().now() - began).nanoseconds * 1e-9, 1),
            "arrived": self.state == MissionStatus.SUCCEEDED,
            "robot_said": list(self.said),
        }


def panel(route: list, start: tuple, title: str, colour: tuple) -> np.ndarray:
    """One trip seen from above, in the map, with the places."""
    scale, margin = 50, 60
    image = np.full((int(10.5 * scale) + margin, int(10 * scale) + margin, 3), 255, np.uint8)

    def pixel(x: float, y: float) -> tuple[int, int]:
        return int((x + 1) * scale) + 20, int((10 - y) * scale) + margin

    points = np.array([pixel(x - start[0], y - start[1]) for x, y in route])
    cv2.polylines(image, [points], False, colour, 3, cv2.LINE_AA)
    for name, (x, y) in {**SPOTS, "start": (0.0, 0.0)}.items():
        cv2.circle(image, pixel(x, y), 9, (60, 60, 60), -1, cv2.LINE_AA)
        at = (pixel(x, y)[0] + 12, pixel(x, y)[1] - 10)
        cv2.putText(image, name, at, 0, 0.6, (60, 60, 60), 1, cv2.LINE_AA)
    cv2.putText(image, title, (16, 34), 0, 0.75, colour, 2, cv2.LINE_AA)
    return image


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--out", type=Path, default=Path("out/order_check"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    simulation = Simulation(args.out / "launch.log", f"seed:={args.seed}")
    node = None
    try:
        rclpy.init()
        node = Check()

        def up() -> bool:
            heard = node.order.get_subscription_count() > 0
            return bool(node.at and heard and node.save.service_is_ready())

        node.spin(150.0, up)
        node.spin(25.0)
        for name, (x, y) in SPOTS.items():
            request = SavePlace.Request(name=name, use_current_pose=False)
            request.pose.position.x, request.pose.position.y = x, y
            request.pose.orientation.w = 1.0
            done = node.save.call_async(request)
            node.spin(10.0, done.done)
        report, panels = {}, []
        start = node.at
        for key, words in (
            ("as_spoken", f"visit {TRIP}"),
            ("best_order", f"visit {TRIP} in the best order"),
        ):
            report[key] = node.trip(words)
            print(json.dumps(report[key]), flush=True)
            title = f"{key.replace('_', ' ')}: {report[key]['driven_m']} m driven"
            colour = (40, 40, 220) if key == "as_spoken" else (40, 150, 40)
            panels.append(panel(node.route, start, title, colour))
            home = node.trip("return home")
            print(f"home again: {home['arrived']}", flush=True)
        gap = np.full((panels[0].shape[0], 4, 3), 200, np.uint8)
        picture = np.hstack([panels[0], gap, panels[1]])
        cv2.imwrite(str(args.out / "routes.jpg"), picture, [cv2.IMWRITE_JPEG_QUALITY, 85])
        (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    finally:
        leave(node)
        simulation.stop()
    finish(True)
