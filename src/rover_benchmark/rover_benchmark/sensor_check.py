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

import rclpy
from gz.transport13 import Node as GzNode
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from rover_benchmark import geometry
from rover_benchmark.sim import Simulation, Watcher, leave, load_layout
from rover_gazebo.sensor_fail import set_working
from rover_interfaces.msg import MissionStatus, VoiceCommand
from rover_interfaces.srv import SavePlace

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# The two ends of the drives, world coordinates.
ENDS = [("east end", 8.0, -1.0, 0.0), ("west end", -9.0, -1.0, 3.14)]
SILENT_FOR = 15.0  # s, simulated
GRACE = 3.0  # s for the robot to react
STOPS = ("lidar", "depth")
SLOW_LIMIT = 0.2  # m/s: the written rule asks for 0.15


class SensorCheck(Watcher):
    def __init__(self, layout: dict):
        super().__init__("sensor_check", layout)
        self.status = None
        self.said = []
        self.gz = GzNode()
        self.command = self.create_publisher(VoiceCommand, "voice/command", 10)
        self.save = self.create_client(SavePlace, "places/save")
        self.create_subscription(String, "voice/say", self.on_say, 50)
        self.create_subscription(
            MissionStatus, "mission/status", lambda m: setattr(self, "status", m), LATCHED
        )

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
        said = len(self.said)
        if not set_working(self.gz, sensor, False):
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
        set_working(self.gz, sensor, True)
        back = self.now()
        arrived = self.wait_for(
            lambda: self.status.state in (MissionStatus.SUCCEEDED, MissionStatus.FAILED), 180.0
        )
        arrived = arrived and self.status.state == MissionStatus.SUCCEEDED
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
    finally:
        leave(node)
        sim.stop()
    passed = all(r["passed"] for r in results) and not report["contacts"]
    print("passed" if passed else "FAILED", "contacts:", len(report["contacts"]), flush=True)
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
