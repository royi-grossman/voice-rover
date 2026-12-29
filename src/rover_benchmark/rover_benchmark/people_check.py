"""How well the robot recognises, places and tracks people, judged against ground truth.

    ros2 run rover_benchmark people_check --out out/people_check --quality high

Three people walk in front of the robot, two across its view and one away from it and back, so that
they hide one another. The robot first stands still, then looks from side to side. Ground truth is
used to judge, never to steer. Runs until enough simulated time has passed: in software rendering
the `high` world takes many times as long.
"""

import argparse
import bisect
import copy
import json
import math
import subprocess
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Twist
from PIL import Image as Picture
from PIL import ImageDraw
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray

from rover_benchmark import geometry
from rover_benchmark.people_score import Camera, Score, Truth
from rover_benchmark.sim import Simulation, Watcher, finish, leave, load_layout
from rover_gazebo import layout as layout_lib
from rover_interfaces.msg import PersonArray

START = {"x": -10.0, "y": -5.2, "yaw": 0.0}
WALKERS = [
    {"name": "away_and_back", "speed": 0.7, "route": [[-8.4, -3.3], [1.5, -3.3]]},
    {"name": "crossing_near", "speed": 0.6, "route": [[-7.6, -6.2], [-7.6, -4.0]]},
    {"name": "crossing_far", "speed": 0.8, "route": [[-5.0, -6.2], [-5.0, -4.0]]},
]
REACH = 8.0  # m up to which the robot is meant to track people
SWING = 0.6  # rad to either side
SWING_PERIOD = 12.0  # s
STATUE = "person_standing"  # mesh of the world_quality:=high props that shows a person


def write_layout(layout: dict, path: Path) -> dict:
    layout = copy.deepcopy(layout)
    layout["start"], layout["people"] = START, WALKERS
    path.write_text(yaml.safe_dump(layout))
    return layout


def statues(layout: dict, quality: str) -> dict[str, tuple[float, float]]:
    """Mannequins count as people: that is what they look like."""
    names = {p["name"] for p in layout["props"] if p.get("model") == STATUE}
    boxes = layout_lib.boxes(layout, "props")
    return {b.name: (b.x, b.y) for b in boxes if b.name in names and quality == "high"}


def seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def matrix(q) -> np.ndarray:
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


class History:
    """Where something was over the last seconds."""

    def __init__(self):
        self.entries = deque(maxlen=2000)  # (time, x, y, yaw)

    def add(self, stamp: float, x: float, y: float, yaw: float = 0.0) -> None:
        if not self.entries or stamp > self.entries[-1][0]:
            self.entries.append((stamp, x, y, yaw))

    def at(self, stamp: float) -> tuple[float, float, float] | None:
        """Interpolated pose, None outside the recorded time."""
        entries = list(self.entries)  # the simulator adds to it from its own thread
        later = bisect.bisect_left(entries, stamp, key=lambda e: e[0])
        if later in (0, len(entries)):
            return None
        (t0, x0, y0, a0), (t1, x1, y1, a1) = entries[later - 1], entries[later]
        f = (stamp - t0) / (t1 - t0)
        turn = math.remainder(a1 - a0, math.tau)
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), a0 + f * turn

    def velocity(self, stamp: float, span: float = 0.2) -> tuple[float, float]:
        a, b = self.at(stamp - span), self.at(stamp)
        return ((b[0] - a[0]) / span, (b[1] - a[1]) / span) if a and b else (0.0, 0.0)


def cpu_seconds(pattern: str) -> float | None:
    """Processor time used so far by the process whose command line contains `pattern`."""
    found = subprocess.run(["pgrep", "-f", pattern], capture_output=True, text=True)
    pids = found.stdout.split()
    if not pids:
        return None
    fields = Path(f"/proc/{pids[-1]}/stat").read_text().rsplit(")", 1)[1].split()
    return (int(fields[11]) + int(fields[12])) / 100.0


class PeopleWatcher(Watcher):
    """Scores /people/detections and /people/tracks against the true positions."""

    def __init__(self, name: str, layout: dict, standing: dict):
        self.histories = {"rover": History()}
        super().__init__(name, layout)
        self.standing = standing
        self.score = Score([b for b in layout_lib.all_boxes(layout) if b.name not in standing])
        self.scoring = False
        self.heard = False  # tracks are published once there is a map to put them on
        self.camera_info = None
        self.waiting = deque()  # messages whose time the ground truth has not reached yet
        self.delays = []
        self.pictures = deque(maxlen=30)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(
            CameraInfo, "camera/camera_info", self.on_camera_info, qos_profile_sensor_data
        )
        self.create_subscription(Detection2DArray, "people/detections", self.on_found, 50)
        self.create_subscription(PersonArray, "people/tracks", self.on_found, 50)

    def on_camera_info(self, msg: CameraInfo) -> None:
        self.camera_info = msg

    def on_truth(self, msg) -> None:
        super().on_truth(msg)
        self.histories["rover"].add(seconds(msg.header.stamp), *self.truth)
        while self.waiting and seconds(self.waiting[0].header.stamp) <= self.known_until():
            self.judge(self.waiting.popleft())

    def on_dynamic_poses(self, msg) -> None:
        super().on_dynamic_poses(msg)
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for name, position in self.people.items():
            self.histories.setdefault(name, History()).add(stamp, *position)

    def known_until(self) -> float:
        return min(h.entries[-1][0] if h.entries else 0.0 for h in list(self.histories.values()))

    def on_found(self, msg) -> None:
        self.heard = self.heard or isinstance(msg, PersonArray)
        if self.scoring:
            if isinstance(msg, PersonArray):
                self.delays.append(self.now() - seconds(msg.header.stamp))
            self.waiting.append(msg)

    def true_people(self, stamp: float) -> list[Truth]:
        people = [Truth(name, x, y) for name, (x, y) in self.standing.items()]
        for name, history in list(self.histories.items()):
            place = history.at(stamp)
            if name != "rover" and place:
                people.append(Truth(name, *place[:2], *history.velocity(stamp)))
        return people

    def true_camera(self, stamp: float) -> Camera | None:
        """From the robot's true pose and the camera's place on the robot."""
        robot, info = self.histories["rover"].at(stamp), self.camera_info
        try:
            mount = self.tf.lookup_transform("base_footprint", "camera_optical_frame", Time())
        except TransformException:
            return None
        if robot is None or info is None:
            return None
        x, y, yaw = robot
        c, s = math.cos(yaw), math.sin(yaw)
        turn = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        t, k = mount.transform.translation, info.k
        position = turn @ (t.x, t.y, t.z) + (x, y, 0.0)
        rotation = turn @ matrix(mount.transform.rotation)
        return Camera(k[0], k[4], k[2], k[5], info.width, info.height, rotation, position)

    def judge(self, msg) -> None:
        stamp = seconds(msg.header.stamp)
        camera, people = self.true_camera(stamp), self.true_people(stamp)
        if camera is None:
            return
        if isinstance(msg, Detection2DArray):
            boxes = []
            for d in msg.detections:
                x, y = d.bbox.center.position.x, d.bbox.center.position.y
                w, h = d.bbox.size_x / 2, d.bbox.size_y / 2
                boxes.append((x - w, y - h, x + w, y + h))
            self.score.add_boxes(camera, people, boxes)
            return
        eye = tuple(camera.position[:2])
        self.score.add_tracks(stamp, eye, REACH, camera, people, self.to_world(msg))

    def to_world(self, msg: PersonArray) -> list[tuple]:
        """The map's origin is where the robot was switched on."""
        start = self.layout["start"]
        c, s = math.cos(start["yaw"]), math.sin(start["yaw"])
        tracks = []
        for p in msg.people:
            x, y = p.pose.pose.position.x, p.pose.pose.position.y
            vx, vy = p.twist.twist.linear.x, p.twist.twist.linear.y
            world = geometry.to_world(start, x, y)
            tracks.append((p.id, *world, c * vx - s * vy, s * vx + c * vy, p.unseen))
        return tracks


class PeopleCheck(PeopleWatcher):
    def __init__(self, layout: dict, standing: dict, out: Path):
        super().__init__("people_check", layout, standing)
        self.out = out
        self.cmd = self.create_publisher(Twist, "cmd_vel_nav", 10)
        self.create_subscription(Image, "camera/image_raw", self.on_image, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, "people/detections", self.on_boxes, 10)
        self.saved = -math.inf

    def on_image(self, msg: Image) -> None:
        self.pictures.append(msg)

    def on_boxes(self, msg: Detection2DArray) -> None:
        """Every ten seconds a picture with the boxes, to see what the numbers are about."""
        stamp = seconds(msg.header.stamp)
        image = next((p for p in self.pictures if p.header.stamp == msg.header.stamp), None)
        if not self.scoring or image is None or stamp - self.saved < 10.0:
            return
        self.saved = stamp
        picture = Picture.frombytes("RGB", (image.width, image.height), bytes(image.data))
        draw = ImageDraw.Draw(picture)
        for d in msg.detections:
            x, y = d.bbox.center.position.x, d.bbox.center.position.y
            w, h = d.bbox.size_x / 2, d.bbox.size_y / 2
            draw.rectangle([x - w, y - h, x + w, y + h], outline=(255, 60, 0), width=2)
            draw.text((x - w, y - h - 12), f"{d.results[0].hypothesis.score:.2f}", (255, 60, 0))
        picture.save(self.out / f"seen_{stamp:06.1f}.jpg", quality=85)

    def run(self, seconds_each: float) -> dict:
        everyone = {w["name"] for w in WALKERS}
        ready = self.wait_for(
            lambda: self.camera_info and self.heard and everyone <= set(self.histories), 600
        )
        if not ready:
            raise RuntimeError("no ground truth or no tracks, see launch.log")
        print(f"[{self.now():.1f}] started", flush=True)
        self.scoring = True
        self.watch_sensors()
        cpu, wall, begin = cpu_seconds("lib/rover_people/people_node"), time.monotonic(), self.now()
        self.wait_for(lambda: self.now() - begin > seconds_each, math.inf)
        turning = self.now()
        while (t := self.now() - turning) < seconds_each:
            command = Twist()
            rate = math.tau / SWING_PERIOD
            command.angular.z = SWING * rate * math.cos(rate * t)
            self.cmd.publish(command)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.cmd.publish(Twist())
        elapsed = self.now() - begin
        used = cpu_seconds("lib/rover_people/people_node")
        return {
            "sim_seconds": round(elapsed, 1),
            "real_time_factor": round(elapsed / (time.monotonic() - wall), 2),
            # Per simulated second: what the node takes of one core when the simulation keeps up.
            "cpu_cores": round((used - cpu) / elapsed, 2) if cpu and used else None,
            "camera": self.sensor_report(),
            "delay_median_sim_s": round(float(np.median(self.delays)), 2) if self.delays else None,
            **self.score.report(),
        }

    def wait_for(self, condition, wall_seconds: float) -> bool:
        end = time.monotonic() + wall_seconds
        while not condition():
            if time.monotonic() > end:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/people_check"))
    parser.add_argument("--quality", choices=("low", "high"), default="high", help="world detail")
    parser.add_argument("--seconds", type=float, default=60.0, help="simulated, still and turning")
    parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    layout = write_layout(load_layout(), args.out / "layout.yaml")
    simulation = Simulation(
        args.out / "launch.log",
        f"layout:={(args.out / 'layout.yaml').resolve()}",
        f"world_quality:={args.quality}",
        f"seed:={args.seed}",
        "speech:=false",
    )
    rclpy.init()
    node = None
    try:
        node = PeopleCheck(layout, statues(layout, args.quality), args.out)
        report = {"world": args.quality, "seed": args.seed, **node.run(args.seconds)}
        report["crashed_processes"] = simulation.crashed()
    finally:
        leave(node)
        simulation.stop()
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    finish(True)
