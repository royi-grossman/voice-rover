"""What the benchmarks share: running the simulation and watching it through ground truth."""

import contextlib
import math
import os
import signal
import subprocess
import sys
import threading
from pathlib import Path
from typing import NoReturn

import rclpy
from ament_index_python.packages import get_package_share_directory
from apriltag_msgs.msg import AprilTagDetectionArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, PointCloud2

from rover_benchmark import geometry, judge
from rover_gazebo import layout as layout_lib
from rover_gazebo import vehicles
from rover_gazebo.pose_feed import PoseFeed

PERSON_RADIUS = 0.2
STILL = 0.03  # m/s and rad/s below which the robot is standing


def load_layout(name: str = "warehouse") -> dict:
    share = Path(get_package_share_directory("rover_gazebo"))
    return layout_lib.load(layout_lib.find(name, share))


def search_timeout(layout: dict) -> float:
    """Simulated seconds a search may take, exploring included: 600 in the default hall of
    24 x 16 m, more in a larger one by its floor area."""
    return 600.0 * math.prod(layout["size"]) / (24.0 * 16.0)


def movers(layout: dict) -> list[str]:
    """Names of all people and vehicles."""
    return [m["name"] for m in layout["people"] + layout.get("vehicles", [])]


def heading(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Simulation:
    """The whole robot, or what `launch` names, with ground truth, logging to `log`."""

    def __init__(self, log: Path, *arguments: str, launch=("rover_bringup", "rover.launch.py")):
        # Programs that were killed earlier have left their shared memory behind, 8 MB each. This
        # removes only what nobody uses; without Fast DDS there is nothing to remove.
        subprocess.run(["fastdds", "shm", "clean"], stdout=subprocess.DEVNULL, check=False)
        self.path = log
        self.log = log.open("w")
        self.process = subprocess.Popen(
            [
                "ros2",
                "launch",
                *launch,
                "ground_truth:=true",
                *arguments,
            ],
            stdout=self.log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    def alive(self) -> bool:
        return self.process.poll() is None

    def crashed(self) -> list[str]:
        """Processes that have died. Ask before stop(), which kills them all."""
        text = self.path.read_text(errors="replace")
        return [line.strip()[:200] for line in text.splitlines() if "process has died" in line]

    def stop(self) -> None:
        os.killpg(self.process.pid, signal.SIGINT)
        with contextlib.suppress(subprocess.TimeoutExpired):
            self.process.wait(timeout=20)
        # Also when launch has ended: now and then Gazebo locks itself up in its signal handler.
        with contextlib.suppress(ProcessLookupError):
            os.killpg(self.process.pid, signal.SIGKILL)
        with contextlib.suppress(subprocess.TimeoutExpired):
            self.process.wait(timeout=20)
        self.log.close()


def leave(*nodes: Node | None, patience: float = 20.0) -> None:
    """Call before Python exits: a node still alive then is torn down after the parts of Fast DDS
    it needs, which crashes the process. And call it before the simulation is stopped: a program
    that is killed may keep a lock in shared memory for which the node would wait for ever.

    A node that waits all the same is left behind after `patience` seconds: the result matters."""

    def close():
        for node in nodes:
            if node:
                node.destroy_node()
        rclpy.try_shutdown()

    if sys.exc_info()[0]:  # no result will come, and finish() is not reached
        signal.signal(signal.SIGALRM, signal.SIG_DFL)
        signal.alarm(120)
    closing = threading.Thread(target=close, daemon=True)
    closing.start()
    closing.join(patience)
    if closing.is_alive():
        print("a node did not close, going on without it", flush=True)


def finish(passed: bool) -> NoReturn:
    """The end of a check whose result is written. Python would still wait for threads and for
    Fast DDS here, now and then for ever: a check that had passed stood still for 48 minutes."""
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0 if passed else 1)


class Watcher(Node):
    """A node that knows where the robot and the people really are, and what the robot touches."""

    def __init__(self, name: str, layout: dict, **node):
        """`node`: more for rclpy's Node, such as the namespace of one robot of several."""
        super().__init__(name, parameter_overrides=[Parameter("use_sim_time", value=True)], **node)
        self.layout = layout
        signs = [
            layout_lib.Box(f"sign_{s['id']}", *s["pose"], 0.02, 0.4, 0.76) for s in layout["signs"]
        ]
        self.boxes = layout_lib.all_boxes(layout) + signs
        self.people = {}
        self.vehicles = {}  # the box each vehicle fills at the moment
        self.truth = None
        self.speed = 0.0
        self.turn = 0.0
        self.still_since = None  # sim time, None while the robot moves
        self.driven = 0.0
        self.track = []
        self.clearance = (math.inf, "")
        self.speed_when_closest = 0.0
        self.person_clearance_moving = math.inf
        self.collisions = []
        self.touching = set()
        self.create_subscription(Odometry, "ground_truth/odom", self.on_truth, 20)
        # What gets through from the camera. Its information message is small and always arrives;
        # the sign detector answers every image it gets.
        self.taken = 0
        self.received = {"images": 0, "depth": 0}
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, "camera/camera_info", self.on_picture, qos)
        self.create_subscription(
            AprilTagDetectionArray, "detections", lambda m: self.on_arrival("images"), qos
        )
        self.create_subscription(
            PointCloud2, "camera/points", lambda m: self.on_arrival("depth"), qos, raw=True
        )
        # People have no ROS topics; ask the simulator directly.
        self.poses = PoseFeed(self.on_dynamic_poses)

    def destroy_node(self):
        self.poses.close()
        super().destroy_node()

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def stamp(self) -> float:
        return round(self.now(), 2)

    def on_picture(self, msg: CameraInfo):
        self.taken += 1

    def on_arrival(self, kind: str):
        self.received[kind] += 1

    def watch_sensors(self):
        """Starts counting: call when the robot is up."""
        self.taken = 0
        self.received = dict.fromkeys(self.received, 0)

    def sensor_report(self) -> dict:
        blind = judge.blind_sensors(self.taken, self.received)
        if blind:
            print(
                f"THE ROBOT IS BLIND: the camera took {self.taken} pictures, of which its programs "
                f"received {self.received}. See docker/fastdds.xml.",
                flush=True,
            )
        return {"pictures": self.taken, **self.received, "blind": blind}

    def still(self) -> bool:
        return self.speed < STILL and self.turn < STILL

    def on_dynamic_poses(self, msg):
        names = {p["name"] for p in self.layout["people"]}
        seen = {p.name: (p.position.x, p.position.y) for p in msg.pose if p.name in names}
        self.people = {**self.people, **seen}
        known = {v["name"]: v for v in self.layout.get("vehicles", [])}
        boxes = {
            p.name: vehicles.box(known[p.name], p.position.x, p.position.y, heading(p.orientation))
            for p in msg.pose
            if p.name in known
        }
        self.vehicles = {**self.vehicles, **boxes}

    def observed(self) -> list[str]:
        """The people and vehicles whose true position is known."""
        return sorted([*self.people, *self.vehicles])

    def on_truth(self, msg: Odometry):
        p, yaw = msg.pose.pose.position, heading(msg.pose.pose.orientation)
        if self.truth:
            self.driven += math.hypot(p.x - self.truth[0], p.y - self.truth[1])
        self.truth = (p.x, p.y, yaw)
        self.speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.turn = abs(msg.twist.twist.angular.z)
        if not self.still():
            self.still_since = None
        elif self.still_since is None:
            self.still_since = self.now()
        if not self.track or math.dist(self.track[-1][:2], self.truth[:2]) > 0.05:
            self.track.append(self.truth)
        points = geometry.footprint_points(*self.truth)
        for box in [*self.boxes, *self.vehicles.values()]:
            if math.hypot(box.x - p.x, box.y - p.y) < max(box.size_x, box.size_y) / 2 + 1.0:
                self.note_clearance(geometry.box_clearance(points, box), box.name)
        for name, (x, y) in self.people.items():
            clearance = geometry.disc_clearance(points, x, y, PERSON_RADIUS)
            self.note_clearance(clearance, name)
            self.person_clearance_moving = judge.nearest_while_moving(
                self.person_clearance_moving, clearance, self.speed
            )

    def note_clearance(self, value: float, name: str):
        if value < self.clearance[0]:
            self.clearance = (value, name)
            self.speed_when_closest = round(self.speed, 2)
        if value > 0.05:
            self.touching.discard(name)
        elif value <= 0.0 and name not in self.touching:
            self.touching.add(name)
            # Its motion tells a robot that drove into something from one that was walked into.
            contact = {
                "with": name,
                "at": [round(v, 2) for v in self.truth],
                "t": self.stamp(),
                "robot_speed": round(self.speed, 2),
                "robot_turn": round(self.turn, 2),
            }
            if name in self.people:
                contact["person_at"] = [round(v, 2) for v in self.people[name]]
            if name in self.vehicles:
                box = self.vehicles[name]
                contact["vehicle_at"] = [round(v, 2) for v in (box.x, box.y, box.yaw)]
            self.collisions.append(contact)
            print(f"contact: {contact}", flush=True)
