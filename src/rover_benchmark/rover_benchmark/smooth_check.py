"""Drives fixed legs and measures how calmly: the true path against the plan in force.

Legs across open floor and along an aisle of the warehouse, always the same order from the same
start. Positions are the simulator's true ones; the plan is what Nav2 published last.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Path as PathMessage
from PIL import Image, ImageDraw

from rover_benchmark import geometry, smooth
from rover_benchmark.nav_check import NavCheck
from rover_benchmark.sim import Simulation, leave, load_layout
from rover_gazebo import layout as layout_lib

# World coordinates (x, y, yaw): open floor, up an aisle, back down it, across the hall.
LEGS = [(-2.5, -4.6, 1.57), (-2.5, 6.0, -1.57), (-2.5, -4.6, 0.0), (8.0, -2.8, 0.0)]


class SmoothCheck(NavCheck):
    def __init__(self, layout: dict):
        super().__init__(layout, LEGS, "smooth_check")
        self.plan = np.empty((0, 2))
        self.plans = 0
        self.offsets: list[float] = []
        self.path: list[tuple[float, float]] = []
        self.create_subscription(PathMessage, "plan", self.on_plan, 10)

    def on_plan(self, msg: PathMessage):
        self.plan = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])
        self.plans += 1

    def on_truth(self, msg):
        super().on_truth(msg)
        x, y, _ = geometry.to_map(self.layout["start"], *self.truth)
        if not self.path or math.dist(self.path[-1], (x, y)) > 0.02:
            self.path.append((x, y))
            if len(self.plan):
                self.offsets.append(smooth.offset((x, y), self.plan))

    def leg(self, goal) -> dict:
        self.plan, self.plans, self.offsets, self.path = np.empty((0, 2)), 0, [], []
        self.person_clearance_moving = math.inf
        before = len(self.collisions)
        first = None
        result_box = {}

        def remember(msg):
            result_box.setdefault("plan", msg)

        watch = self.create_subscription(PathMessage, "plan", remember, 10)
        result = self.navigate(*goal)
        self.destroy_subscription(watch)
        path = np.array(self.path)
        if "plan" in result_box:
            first = np.array(
                [[p.pose.position.x, p.pose.position.y] for p in result_box["plan"].poses]
            )
        changes, degrees = smooth.turning(path)
        planned = smooth.length(first) if first is not None else 0.0
        return result | {
            "driven_over_planned": round(smooth.length(smooth.resample(path, 0.05)) / planned, 3)
            if planned
            else None,
            "offset_mean_cm": round(100 * float(np.mean(self.offsets)), 1),
            "offset_p95_cm": round(100 * float(np.percentile(self.offsets, 95)), 1),
            "bend_changes_per_m": round(changes, 2),
            "turned_deg_per_m": round(degrees, 1),
            "plans": self.plans,
            "person_clearance_moving": round(self.person_clearance_moving, 2)
            if math.isfinite(self.person_clearance_moving)
            else None,
            "contacts": len(self.collisions) - before,
            "path": [[round(float(a), 3), round(float(b), 3)] for a, b in path],
        }


def picture(layout: dict, legs: list, out: Path, scale: int = 50) -> None:
    """The hall from above with the driven paths."""
    width, depth = layout["size"]
    image = Image.new("RGB", (int(width * scale), int(depth * scale)), (20, 26, 34))
    draw = ImageDraw.Draw(image)

    def at(x, y):
        return (x + width / 2) * scale, (depth / 2 - y) * scale

    for box in layout_lib.all_boxes(layout):
        c, s = math.cos(box.yaw), math.sin(box.yaw)
        half = [(box.size_x / 2, box.size_y / 2), (-box.size_x / 2, box.size_y / 2)]
        corners = half + [(-u, -v) for u, v in half]
        draw.polygon(
            [at(box.x + c * u - s * v, box.y + s * u + c * v) for u, v in corners],
            fill=(110, 122, 138),
        )
    colours = [(245, 183, 74), (61, 214, 198), (232, 121, 249), (138, 180, 255)]
    for leg, colour in zip(legs, colours, strict=False):
        world = [geometry.to_world(layout["start"], x, y) for x, y in leg["path"]]
        if len(world) > 1:
            draw.line([at(x, y) for x, y in world], fill=colour, width=3, joint="curve")
    image.save(out / "paths.png")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("out/smooth_check"))
    parser.add_argument("--seed", type=int, default=1, help="odometry and IMU noise")
    parser.add_argument("--no-people", action="store_true")
    args, extra = parser.parse_known_args()
    args.out.mkdir(parents=True, exist_ok=True)
    layout = load_layout()
    simulation = Simulation(
        args.out / "launch.log",
        f"seed:={args.seed}",
        f"people:={'false' if args.no_people else 'true'}",
        *extra,
    )
    node = None
    try:
        rclpy.init()
        node = SmoothCheck(layout)
        if not node.spin_until(lambda: node.truth and node.map, 120):
            raise RuntimeError("no ground truth or map, see launch.log")
        if not node.client.wait_for_server(timeout_sec=60):
            raise RuntimeError("Nav2 did not come up, see launch.log")
        sim_start, wall = node.now(), time.monotonic()
        legs = []
        for goal in LEGS:
            legs.append(node.leg(goal))
            print(json.dumps({k: v for k, v in legs[-1].items() if k != "path"}), flush=True)
        factor = (node.now() - sim_start) / (time.monotonic() - wall)
        picture(layout, legs, args.out)
        report = {"seed": args.seed, "real_time_factor": round(factor, 2), "legs": legs}
        (args.out / "report.json").write_text(json.dumps(report))
        done = [leg for leg in legs if leg["status"] == "succeeded"]
        metres = sum(leg["distance_driven"] for leg in done) or 1
        total = {
            key: round(sum(leg[key] * leg["distance_driven"] for leg in done) / metres, 2)
            for key in (
                "driven_over_planned",
                "offset_mean_cm",
                "offset_p95_cm",
                "bend_changes_per_m",
                "turned_deg_per_m",
            )
        }
        total |= {
            "succeeded": len(done),
            "contacts": sum(leg["contacts"] for leg in legs),
            "seconds": round(sum(leg["seconds"] for leg in done), 1),
            "metres": round(metres, 1),
            "rtf": report["real_time_factor"],
        }
        print("TOTAL", json.dumps(total), flush=True)
    finally:
        leave(node)
        simulation.stop()
