"""Drive to three goals through unmapped space and judge the run against ground truth.

Starts the whole simulation itself, so a single command is enough:

    ros2 run rover_benchmark nav_check --out out/nav_check

--goals N drives only the first N goals. Exits 0 only if every goal driven is reached without
touching anything.
"""

import argparse
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from PIL import Image, ImageDraw
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from rover_benchmark import geometry
from rover_gazebo import layout as layout_lib

# World coordinates (x, y, yaw). The first leg has a pallet, invisible to the lidar, lying across
# the straight line from the start.
GOALS = [(-2.0, -5.3, 0.0), (8.5, 1.0, 1.57), (-2.5, 6.3, 1.57)]
GOAL_TIMEOUT = 150.0  # simulated seconds
PERSON_RADIUS = 0.2
ARRIVAL_TOLERANCE = 0.6


class NavCheck(Node):
    def __init__(self, layout: dict, goals: list):
        super().__init__("nav_check", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.layout = layout
        self.goals = goals
        signs = [
            layout_lib.Box(f"sign_{s['id']}", *s["pose"], 0.02, 0.4, 0.76) for s in layout["signs"]
        ]
        self.boxes = layout_lib.all_boxes(layout) + signs
        self.people = {}
        self.truth = None
        self.track = []
        self.clearance = (math.inf, "")
        self.map = self.costmap = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, "ground_truth/odom", self.on_truth, 10)
        self.create_subscription(OccupancyGrid, "map", lambda m: setattr(self, "map", m), latched)
        self.create_subscription(
            OccupancyGrid, "global_costmap/costmap", lambda m: setattr(self, "costmap", m), latched
        )
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        # People have no ROS topics; ask the simulator directly.
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, "/world/warehouse/dynamic_pose/info", self.on_dynamic_poses)

    def on_dynamic_poses(self, msg):
        names = {p["name"] for p in self.layout["people"]}
        self.people = {p.name: (p.position.x, p.position.y) for p in msg.pose if p.name in names}

    def on_truth(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.truth = (p.x, p.y, yaw)
        self.track.append(self.truth)
        points = geometry.footprint_points(*self.truth)
        for box in self.boxes:
            if math.hypot(box.x - p.x, box.y - p.y) < max(box.size_x, box.size_y) / 2 + 1.0:
                self.note_clearance(geometry.box_clearance(points, box), box.name)
        for name, (x, y) in self.people.items():
            self.note_clearance(geometry.disc_clearance(points, x, y, PERSON_RADIUS), name)

    def note_clearance(self, value: float, name: str):
        if value < self.clearance[0]:
            self.clearance = (value, name)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_until(self, condition, wall_timeout: float) -> bool:
        deadline = time.monotonic() + wall_timeout
        while not condition():
            if time.monotonic() > deadline:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def localisation_error(self):
        """Distance between where SLAM believes the robot is and where it is."""
        try:
            t = self.tf.lookup_transform("map", "base_footprint", Time()).transform.translation
        except TransformException:
            return None
        x, y, _ = geometry.to_map(self.layout["start"], *self.truth)
        return math.hypot(t.x - x, t.y - y)

    def navigate(self, x: float, y: float, yaw: float) -> dict:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        mx, my, myaw = geometry.to_map(self.layout["start"], x, y, yaw)
        goal.pose.pose.position.x, goal.pose.pose.position.y = mx, my
        goal.pose.pose.orientation.z = math.sin(myaw / 2)
        goal.pose.pose.orientation.w = math.cos(myaw / 2)

        self.clearance = (math.inf, "")
        start_time, start_index = self.now(), len(self.track)
        handle = None
        # Goals are refused until Nav2's lifecycle nodes are active.
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            sending = self.client.send_goal_async(goal)
            self.spin_until(sending.done, 10)
            if sending.done() and sending.result().accepted:
                handle = sending.result()
                break
            self.spin_until(lambda: False, 1.0)
        status = "rejected"
        if handle:
            start_time = self.now()
            result = handle.get_result_async()
            self.spin_until(
                lambda: result.done() or self.now() - start_time > GOAL_TIMEOUT, GOAL_TIMEOUT * 4
            )
            if not result.done():
                handle.cancel_goal_async()
                status = "timeout"
            else:
                succeeded = result.result().status == GoalStatus.STATUS_SUCCEEDED
                status = "succeeded" if succeeded else "failed"

        track = np.array(self.track[start_index:] or [self.truth])
        return {
            "goal": [x, y],
            "status": status,
            "seconds": round(self.now() - start_time, 1),
            "distance_driven": round(float(np.hypot(*np.diff(track[:, :2], axis=0).T).sum()), 2),
            "final_error": round(math.hypot(self.truth[0] - x, self.truth[1] - y), 2),
            "slam_error": round(self.localisation_error() or -1.0, 2),
            "min_clearance": round(self.clearance[0], 3),
            "closest_to": self.clearance[1],
        }

    def save_images(self, out: Path):
        for grid, name in ((self.map, "map"), (self.costmap, "costmap")):
            if grid is None:
                continue
            image, pixel = grid_image(grid)
            image.save(out / f"{name}.png")
            overlay = image.convert("RGB")
            draw = ImageDraw.Draw(overlay)
            start = self.layout["start"]

            def to_pixel(x, y, start=start, pixel=pixel):
                return pixel(*geometry.to_map(start, x, y)[:2])

            for box in layout_lib.boxes(self.layout, "low_obstacles"):
                c, s = math.cos(box.yaw), math.sin(box.yaw)
                corners = [
                    (box.x + c * u - s * v, box.y + s * u + c * v)
                    for u, v in (
                        (box.size_x / 2, box.size_y / 2),
                        (-box.size_x / 2, box.size_y / 2),
                        (-box.size_x / 2, -box.size_y / 2),
                        (box.size_x / 2, -box.size_y / 2),
                    )
                ]
                draw.polygon([to_pixel(*p) for p in corners], outline=(255, 128, 0))
            if len(self.track) > 1:
                draw.line([to_pixel(x, y) for x, y, _ in self.track], fill=(220, 0, 0), width=2)
            for x, y, _ in self.goals:
                px, py = to_pixel(x, y)
                draw.ellipse([px - 4, py - 4, px + 4, py + 4], fill=(0, 160, 0))
            overlay.resize((overlay.width * 2, overlay.height * 2), Image.NEAREST).save(
                out / f"{name}_overlay.png"
            )


def grid_image(grid: OccupancyGrid):
    """Occupancy grid as a greyscale image (north up) and a map-to-pixel function."""
    info = grid.info
    data = np.array(grid.data, dtype=np.int16).reshape(info.height, info.width)
    shade = np.where(data < 0, 128, 255 - data * 255 // 100).astype(np.uint8)
    # Crop to the known area: the rolling costmap is much larger than the warehouse.
    rows, cols = np.nonzero(data >= 0)
    top, bottom = (rows.min(), rows.max() + 1) if rows.size else (0, info.height)
    left, right = (cols.min(), cols.max() + 1) if cols.size else (0, info.width)
    image = Image.fromarray(np.ascontiguousarray(shade[top:bottom, left:right][::-1]))

    def pixel(x, y):
        column = (x - info.origin.position.x) / info.resolution - left
        row = bottom - (y - info.origin.position.y) / info.resolution
        return column, row

    return image, pixel


def run(node: NavCheck, out: Path) -> dict:
    if not node.spin_until(lambda: node.truth and node.map, 90):
        raise RuntimeError("no ground truth or map after 90 s, see launch.log")
    if not node.client.wait_for_server(timeout_sec=60):
        raise RuntimeError("Nav2 did not come up, see launch.log")

    wall_start, sim_start = time.monotonic(), node.now()
    goals = []
    for goal in node.goals:
        goals.append(node.navigate(*goal))
        print(json.dumps(goals[-1]), flush=True)
    sim_time, wall_time = node.now() - sim_start, time.monotonic() - wall_start
    node.save_images(out)
    return {
        "passed": all(
            g["status"] == "succeeded"
            and g["min_clearance"] > 0.0
            and g["final_error"] < ARRIVAL_TOLERANCE
            for g in goals
        ),
        "real_time_factor": round(sim_time / wall_time, 2),
        "sim_seconds": round(sim_time, 1),
        "goals": goals,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/nav_check"))
    parser.add_argument("--no-people", action="store_true")
    parser.add_argument(
        "--goals", type=int, choices=range(1, len(GOALS) + 1), default=len(GOALS), metavar="N"
    )
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    share = Path(get_package_share_directory("rover_gazebo"))
    layout = layout_lib.load(share / "config/warehouse.yaml")
    with (args.out / "launch.log").open("w") as log:
        simulation = subprocess.Popen(
            [
                "ros2",
                "launch",
                "rover_bringup",
                "rover.launch.py",
                "ground_truth:=true",
                "autonomy:=false",
                "speech:=false",
                "rosbridge:=false",
                f"people:={'false' if args.no_people else 'true'}",
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        rclpy.init()
        try:
            node = NavCheck(layout, GOALS[: args.goals])
            report = run(node, args.out)
        finally:
            os.killpg(simulation.pid, signal.SIGINT)
            try:
                simulation.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(simulation.pid, signal.SIGKILL)
            rclpy.try_shutdown()

    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"passed={report['passed']} real_time_factor={report['real_time_factor']}")
    raise SystemExit(0 if report["passed"] else 1)
