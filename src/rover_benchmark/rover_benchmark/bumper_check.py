"""An obstacle no sensor sees, across the robot's way. Does it stop, back off and go round?

    ros2 run rover_benchmark bumper_check --seed 1 --out out/bumper_check

First the robot explores for three minutes: any "something I can't see" then is a false alarm. Then
a wall with a collision shape and no picture, so that lidar and camera look through it, is put
across the way to a place. Ground truth judges only.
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
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from rover_benchmark.sim import Simulation, leave, load_layout
from rover_interfaces.msg import MissionStatus
from rover_interfaces.srv import SavePlace

GOAL = (0.0, 6.0)  # in the map, straight to the left of the start
WALL_AT = (0.0, 3.0)  # in the map
WALL = (1.2, 0.2, 0.6)  # m: wide, deep, high
FRONT = 0.26  # m from the middle of the robot to its front
BUMP = "I've run into something I can't see"


class Check(rclpy.node.Node):
    def __init__(self):
        sim_time = Parameter("use_sim_time", value=True)
        super().__init__("bumper_check", parameter_overrides=[sim_time])
        start = load_layout()["start"]
        self.offset = (start["x"], start["y"])
        self.at = None  # in the map
        self.state = None
        self.said: list[tuple[float, str]] = []
        self.track: list[tuple[float, float, float]] = []  # sim time, x, y
        self.order = self.create_publisher(String, "voice/text_in", 10)
        self.save = self.create_client(SavePlace, "places/save")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, "ground_truth/odom", self.on_truth, 10)
        self.create_subscription(MissionStatus, "mission/status", self.on_status, latched)
        self.create_subscription(String, "voice/say", self.on_say, 10)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_truth(self, msg):
        p = msg.pose.pose.position
        self.at = (p.x - self.offset[0], p.y - self.offset[1])
        self.track.append((self.now(), *self.at))

    def on_status(self, msg):
        self.state = msg.state

    def on_say(self, msg):
        self.said.append((self.now(), msg.data))

    def heard(self, words: str) -> list[float]:
        return [t for t, said in self.said if said.startswith(words)]

    def spin(self, seconds, until=None) -> bool:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if until and until():
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return False

    def go(self, words: str) -> None:
        self.state = None
        self.order.publish(String(data=words))
        self.spin(20.0, lambda: self.state == MissionStatus.NAVIGATING)

    def build_wall(self) -> None:
        x, y = WALL_AT[0] + self.offset[0], WALL_AT[1] + self.offset[1]
        size = " ".join(str(v) for v in WALL)
        sdf = (
            '<sdf version="1.9"><model name="glass"><static>true</static><link name="l">'
            f'<collision name="c"><geometry><box><size>{size}</size></box></geometry></collision>'
            "</link></model></sdf>"
        )
        request = (
            'sdf: "' + sdf.replace('"', '\\"') + '" '
            f"pose: {{position: {{x: {x}, y: {y}, z: {WALL[2] / 2}}}}}"
        )
        subprocess.run(
            ["gz", "service", "-s", "/world/warehouse/create", "--reqtype", "gz.msgs.EntityFactory",
             "--reptype", "gz.msgs.Boolean", "--timeout", "8000", "--req", request],
            check=True, capture_output=True,
        )  # fmt: skip


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--out", type=Path, default=Path("out/bumper_check"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    simulation = Simulation(args.out / "launch.log", f"seed:={args.seed}", "people:=false")
    node = None
    try:
        rclpy.init()
        node = Check()

        def up() -> bool:
            heard = node.order.get_subscription_count() > 0
            return bool(node.at and heard and node.save.service_is_ready())

        node.spin(150.0, up)
        node.spin(25.0)
        place = SavePlace.Request(name="area A", use_current_pose=False)
        place.pose.position.x, place.pose.position.y = GOAL
        place.pose.orientation.z = place.pose.orientation.w = math.sqrt(0.5)
        saved = node.save.call_async(place)
        node.spin(10.0, saved.done)

        node.go("explore")
        node.spin(180.0)
        report = {"false_alarms_while_exploring": len(node.heard(BUMP))}
        node.order.publish(String(data="stop"))
        node.spin(5.0)
        node.go("return home")
        node.spin(300.0, lambda: node.state == MissionStatus.SUCCEEDED)

        node.build_wall()
        node.spin(3.0)
        node.said.clear()
        node.track.clear()
        node.go("go to area A")
        report["bumped"] = node.spin(120.0, lambda: bool(node.heard(BUMP)))
        if report["bumped"]:
            said_at = node.heard(BUMP)[0]
            # Contact: the first moment the front is at the wall's face.
            face = WALL_AT[1] - WALL[1] / 2
            touching = [
                t
                for t, x, y in node.track
                if y + FRONT >= face - 0.03 and abs(x - WALL_AT[0]) < WALL[0] / 2 + 0.23
            ]
            report["touched"] = bool(touching)
            if touching:
                report["seconds_from_contact_to_stop"] = round(said_at - touching[0], 1)
            node.spin(14.0)
            last = node.track[-1][1:]
            deepest = max(y for _, _, y in node.track)
            report["backed_off_m"] = round(deepest - last[1], 2)
            tries = []
            for _ in range(3):  # each bump teaches it one more piece of the wall
                node.said.clear()
                node.go("go to area A")
                node.spin(
                    300.0,
                    lambda: node.heard(BUMP)
                    or node.state in (MissionStatus.SUCCEEDED, MissionStatus.FAILED),
                )
                if node.heard(BUMP):
                    tries.append("bumped")
                    node.spin(14.0)
                    continue
                tries.append("arrived" if node.state == MissionStatus.SUCCEEDED else "gave up")
                break
            report["later_tries"] = tries
        (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))
    finally:
        leave(node)
        simulation.stop()
