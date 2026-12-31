"""Drive to goals through unmapped space and judge the run against ground truth.

Starts the whole simulation itself, so a single command is enough:

    ros2 run rover_benchmark nav_check --out out/nav_check

--goals N drives only the first N goals, --layout warehouse_large drives in the large hall. Exits 0
only if every goal driven is reached without touching anything.
"""

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from PIL import Image, ImageDraw
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from rover_benchmark import geometry, judge
from rover_benchmark.sim import Simulation, Watcher, finish, leave, load_layout, movers
from rover_gazebo import layout as layout_lib

# World coordinates (x, y, yaw). In both halls the first leg has a pallet, invisible to the lidar,
# lying across the straight line from the start.
GOALS = {
    "warehouse": [(-2.0, -5.3, 0.0), (8.5, 1.0, 1.57), (-2.5, 6.3, 1.57)],
    # Into the packing cell, through the doorway of the cold room, and across to the truck.
    "warehouse_large": [(-1.4, -11.5, 0.0), (-11.5, 8.9, 1.57), (11.5, -6.7, 0.0)],
}
GOAL_TIMEOUT = 150.0  # simulated seconds
ARRIVAL_TOLERANCE = 0.6
SILENT, SENT_AGAIN = 5.0, 2  # as in rover_mission: a goal that Nav2 accepts but never begins

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class NavCheck(Watcher):
    def __init__(self, layout: dict, goals: list, name: str = "nav_check"):
        super().__init__(name, layout)
        self.goals = goals
        self.map = self.costmap = None

        self.create_subscription(OccupancyGrid, "map", lambda m: setattr(self, "map", m), LATCHED)
        self.create_subscription(
            OccupancyGrid, "global_costmap/costmap", lambda m: setattr(self, "costmap", m), LATCHED
        )
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")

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

    def accepted(self, goal, heard: list):
        """Sends it until Nav2 takes it: goals are refused until its lifecycle nodes are active.
        `heard` is emptied and gets what Nav2 reports on this goal."""
        heard.clear()
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            sending = self.client.send_goal_async(goal, feedback_callback=heard.append)
            self.spin_until(sending.done, 10)
            if sending.done() and sending.result().accepted:
                return sending.result()
            self.spin_until(lambda: False, 1.0)
        return None

    def begun(self, result, heard: list) -> bool:
        since = self.now()
        self.spin_until(lambda: result.done() or heard or self.now() - since > SILENT, GOAL_TIMEOUT)
        return result.done() or bool(heard)

    def navigate(self, x: float, y: float, yaw: float) -> dict:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        mx, my, myaw = geometry.to_map(self.layout["start"], x, y, yaw)
        goal.pose.pose.position.x, goal.pose.pose.position.y = mx, my
        goal.pose.pose.orientation.z = math.sin(myaw / 2)
        goal.pose.pose.orientation.w = math.cos(myaw / 2)

        self.clearance = (math.inf, "")
        start_time, driven = self.now(), self.driven
        heard = []
        handle = self.accepted(goal, heard)
        status, sent_again = "rejected", 0
        if handle:
            start_time = self.now()
            result = handle.get_result_async()
            while not self.begun(result, heard) and sent_again < SENT_AGAIN:
                print("Nav2 accepted a goal but never began, sending it again", flush=True)
                handle.cancel_goal_async()
                sent_again += 1
                if not (again := self.accepted(goal, heard)):
                    break
                handle, result = again, again.get_result_async()
            # The time it was lost counts.
            self.spin_until(
                lambda: result.done() or self.now() - start_time > GOAL_TIMEOUT, GOAL_TIMEOUT * 4
            )
            if not result.done():
                handle.cancel_goal_async()
                status = "timeout"
            else:
                succeeded = result.result().status == GoalStatus.STATUS_SUCCEEDED
                status = "succeeded" if succeeded else "failed"

        return {
            "goal": [x, y],
            "status": status,
            "sent_again": sent_again,
            "seconds": round(self.now() - start_time, 1),
            "distance_driven": round(self.driven - driven, 2),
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


def run(node: NavCheck, out: Path, people: list) -> dict:
    if not node.spin_until(lambda: node.truth and node.map, 90):
        raise RuntimeError("no ground truth or map after 90 s, see launch.log")
    if not node.client.wait_for_server(timeout_sec=60):
        raise RuntimeError("Nav2 did not come up, see launch.log")

    node.watch_sensors()
    wall_start, sim_start = time.monotonic(), node.now()
    goals = []
    for goal in node.goals:
        goals.append(node.navigate(*goal))
        print(json.dumps(goals[-1]), flush=True)
    sim_time, wall_time = node.now() - sim_start, time.monotonic() - wall_start
    node.save_images(out)
    return {
        "goals_passed": [
            g["status"] == "succeeded"
            and g["min_clearance"] > 0.0
            and judge.arrival_passed(g["distance_driven"], g["final_error"], ARRIVAL_TOLERANCE)
            for g in goals
        ],
        "collisions": node.collisions,
        "camera": node.sensor_report(),
        "people_not_observed": judge.missing_people(people, node.observed()),
        "real_time_factor": round(sim_time / wall_time, 2),
        "sim_seconds": round(sim_time, 1),
        "goals": goals,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/nav_check"))
    parser.add_argument("--no-people", action="store_true")
    parser.add_argument("--layout", choices=GOALS, default="warehouse")
    parser.add_argument("--goals", type=int, choices=(1, 2, 3), default=3, metavar="N")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    layout = load_layout(args.layout)
    places = Path(get_package_share_directory("rover_places")) / "launch/places.launch.py"
    simulation = Simulation(
        args.out / "launch.log",
        f"layout:={args.layout}",
        "autonomy:=false",
        f"extra_launch:={places}",  # reads the images, so that a blind robot is noticed
        "speech:=false",
        "rosbridge:=false",
        f"people:={'false' if args.no_people else 'true'}",
    )
    rclpy.init()
    node = None
    try:
        node = NavCheck(layout, GOALS[args.layout][: args.goals])
        people = [] if args.no_people else movers(layout)
        report = run(node, args.out, people)
        report["crashed_processes"] = simulation.crashed()
    finally:
        leave(node)
        simulation.stop()

    report["passed"] = judge.run_passed(
        report["goals_passed"],
        report["collisions"],
        report["crashed_processes"],
        report["people_not_observed"],
        report["camera"]["blind"],
    )
    (args.out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"passed={report['passed']} real_time_factor={report['real_time_factor']}")
    finish(report["passed"])
