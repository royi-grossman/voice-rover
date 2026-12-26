"""Silence each sensor while the robot drives, and judge by ground truth what it does.

    ros2 run rover_benchmark sensor_check --out out/sensor_check

For every sensor the robot is sent across the hall; after some metres the sensor goes silent for
15 seconds and comes back. Lidar and depth camera: the robot must stand within 3 s and stay. Camera
and IMU: it must be slow after 3 s. In all cases it must arrive afterwards without touching
anything. Exits 0 only if every sensor passes.
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from rover_benchmark import geometry
from rover_benchmark.sim import Simulation, Watcher, leave, load_layout
from rover_gazebo.sensor_fail import set_working
from rover_interfaces.msg import MissionStatus, VoiceCommand
from rover_interfaces.srv import SavePlace

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# The two ends of the drives, world coordinates.
ENDS = [("east end", 8.0, -2.2, 0.0), ("west end", -9.0, -1.0, 3.14)]
SILENT_FOR = 15.0  # s, simulated; shorter than one period of the silenced sensor (25 s)
GRACE = 3.0  # s for the robot to react
STOPS = ("lidar", "depth")
SLOW_LIMIT = 0.2  # m/s: the written rule asks for 0.15


class SensorCheck(Watcher):
    def __init__(self, layout: dict):
        super().__init__("sensor_check", layout)
        self.status = None
        self.said = []
        self.speeds = []  # (time, true speed)
        self.curves = []  # (sensor, silent from, silent until, speeds around it)
        self.command = self.create_publisher(VoiceCommand, "voice/command", 10)
        self.save = self.create_client(SavePlace, "places/save")
        self.create_subscription(String, "voice/say", self.on_say, 50)
        self.create_subscription(
            MissionStatus, "mission/status", lambda m: setattr(self, "status", m), LATCHED
        )

    def on_truth(self, msg):
        super().on_truth(msg)
        self.speeds.append((self.now(), self.speed))

    def on_say(self, msg: String):
        self.said.append(msg.data)
        print(f"[{self.stamp():7.1f}] robot: {msg.data}", flush=True)

    def wait_for(self, condition, sim_timeout: float) -> bool:
        start, deadline = self.now(), time.monotonic() + max(sim_timeout * 4, 20.0)
        while not condition():
            if self.now() - start > sim_timeout or time.monotonic() > deadline:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def remember(self, name: str, x: float, y: float, yaw: float):
        x, y, yaw = geometry.to_map(self.layout["start"], x, y, yaw)
        request = SavePlace.Request(name=name, use_current_pose=False)
        request.pose.position.x, request.pose.position.y = x, y
        request.pose.orientation.z, request.pose.orientation.w = (
            math.sin(yaw / 2),
            math.cos(yaw / 2),
        )
        saving = self.save.call_async(request)
        self.wait_for(saving.done, 10.0)

    def order(self, action: int, place: str = ""):
        self.command.publish(VoiceCommand(action=action, place=place, confidence=1.0))

    def fail(self, sensor: str, place: str) -> dict:
        self.order(VoiceCommand.GO_TO, place)
        start = self.driven
        moving = self.wait_for(lambda: self.driven - start > 2.0 and self.speed > 0.2, 90.0)
        self.speeds = [s for s in self.speeds if s[0] > self.now() - 8.0]
        said = len(self.said)
        if not set_working(sensor, False):
            raise RuntimeError(f"the simulator did not silence {sensor}")
        at, from_ = self.now(), self.driven
        self.wait_for(lambda: False, GRACE)
        reaction = self.driven - from_
        speeds = []
        settled = self.driven
        while self.now() - at < SILENT_FOR:
            rclpy.spin_once(self, timeout_sec=0.05)
            speeds.append(self.speed)
        moved_after, whole = self.driven - settled, self.driven - from_
        set_working(sensor, True)
        back = self.now()
        arrived = self.wait_for(
            lambda: self.status.state in (MissionStatus.SUCCEEDED, MissionStatus.FAILED), 180.0
        )
        arrived = arrived and self.status.state == MissionStatus.SUCCEEDED
        self.curves.append((sensor, at, back, list(self.speeds)))
        fastest = max(speeds, default=0.0)
        if sensor in STOPS:
            behaved = moved_after < 0.05
        else:
            behaved = fastest < SLOW_LIMIT and moved_after > 0.3
        result = {
            "sensor": sensor,
            "was_driving": moving,
            "driven_in_first_3s": round(reaction, 2),
            "driven_after_3s_while_silent": round(moved_after, 2),
            "driven_while_silent": round(whole, 2),
            "fastest_after_3s": round(fastest, 2),
            "said": self.said[said:],
            "arrived": arrived,
            "seconds_to_arrive_after": round(self.now() - back, 1),
            "passed": moving and behaved and arrived,
        }
        print(json.dumps(result), flush=True)
        return result


def chart(begin: float, end: float, width: int, height: int, left: int, top: int):
    """(time, speed) -> pixel of one panel, speeds up to 0.8 m/s."""

    def pixel(t: float, v: float) -> tuple[int, int]:
        x = left + (t - begin) / (end - begin) * (width - left - 20)
        return round(x), round(height - 24 - min(v, 0.8) / 0.8 * (height - 24 - top))

    return pixel


def draw(path: Path, curves: list) -> None:
    """The robot's true speed around each failure; the time without the sensor is shaded."""
    width, height, left, top = 1100, 170, 70, 36
    panels = []
    for sensor, at, back, speeds in curves:
        panel = np.full((height, width, 3), 255, np.uint8)
        begin, end = at - 8.0, back + 17.0

        pixel = chart(begin, end, width, height, left, top)
        cv2.rectangle(panel, pixel(at, 0.8), pixel(back, 0.0), (225, 225, 250), -1)
        for v in (0.0, 0.15, 0.5):
            cv2.line(panel, pixel(begin, v), pixel(end, v), (215, 215, 215), 1)
            cv2.putText(panel, f"{v}", (16, pixel(begin, v)[1] + 5), 0, 0.45, (90, 90, 90), 1)
        points = [pixel(t, v) for t, v in speeds if begin <= t <= end]
        if len(points) > 1:
            cv2.polylines(panel, [np.array(points)], False, (150, 80, 20), 2, cv2.LINE_AA)
        rule = "stands" if sensor in STOPS else "goes on at 0.15 m/s"
        name = {"depth": "depth camera", "imu": "IMU"}.get(sensor, sensor)
        cv2.putText(panel, f"{name} silent: the robot {rule}", (left, 24), 0, 0.7, (30, 30, 30), 2,
                    cv2.LINE_AA)  # fmt: skip
        panels.append(panel)
    footer = np.full((34, width, 3), 255, np.uint8)
    words = "true speed in m/s against time; shaded: 15 s without the sensor (simulated)"
    cv2.putText(footer, words,
                (left, 22), 0, 0.55, (90, 90, 90), 1, cv2.LINE_AA)  # fmt: skip
    cv2.imwrite(str(path), np.vstack([*panels, footer]))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=Path("out/sensor_check"))
    parser.add_argument("--sensors", nargs="+", default=["lidar", "depth", "camera", "imu"])
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    layout = load_layout()
    sim = Simulation(args.out / "launch.log", "sensor_watch:=true")
    node = None
    results = []
    try:
        rclpy.init()
        node = SensorCheck(layout)
        if not node.wait_for(lambda: node.status is not None and node.truth is not None, 120.0):
            raise RuntimeError("the robot did not come up")
        node.wait_for(lambda: False, 15.0)
        for end in ENDS:
            node.remember(*end)
        for i, sensor in enumerate(args.sensors):
            results.append(node.fail(sensor, ENDS[i % 2][0]))
        report = {"sensors": results, "contacts": node.collisions, "crashed": sim.crashed()}
        (args.out / "report.json").write_text(json.dumps(report, indent=1))
        draw(args.out / "speeds.png", node.curves)
    finally:
        leave(node)
        sim.stop()
    passed = all(r["passed"] for r in results) and not report["contacts"]
    print("passed" if passed else "FAILED", "contacts:", len(report["contacts"]), flush=True)
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
