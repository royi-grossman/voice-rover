"""Runs the odometry calibration in the simulator and judges it against ground truth.

    ros2 run rover_benchmark calibration_check --seed 1 --out out/calibration_check

The simulated wheel odometry is wrong by known amounts (sensor_model: 2 % long, 3 % short in turns);
the calibration does not know them. The truth is used for judging only.
"""

import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry

from rover_benchmark.sim import Simulation, finish, leave
from rover_calibration import core
from rover_calibration.node import Calibrator, report

START = "start: {x: -10.5, y: -5.5, yaw: 0.0}"
FREE = "start: {x: -8.5, y: -2.0, yaw: 0.0}"  # room for a square on both sides


def layout_with_room(out: Path) -> Path:
    share = Path(get_package_share_directory("rover_gazebo"))
    text = (share / "config/warehouse.yaml").read_text()
    assert START in text
    target = (out / "layout.yaml").resolve()
    target.write_text(text.replace(START, FREE))
    return target


def path(samples, distance: float, turn: float) -> np.ndarray:
    return np.array(
        [core.replay(samples[:n], distance, turn)[:2] for n in range(1, len(samples), 3)]
    )


def picture(target: Path, lines: list) -> None:
    """The paths (label, points in metres, colour) seen from above."""
    low = np.min([p.min(axis=0) for _, p, _ in lines], axis=0) - 0.25
    high = np.max([p.max(axis=0) for _, p, _ in lines], axis=0) + 0.25
    scale = 600.0 / (high - low).max()
    size = ((high - low) * scale).astype(int)
    image = np.full((size[1] + 90, max(size[0], 620), 3), 255, np.uint8)
    for row, (label, points, colour) in enumerate(lines):
        at = ((points - low) * scale).astype(int)
        at[:, 1] = size[1] - at[:, 1]
        cv2.polylines(image, [at + (0, 90)], False, colour, 2, cv2.LINE_AA)
        cv2.circle(image, tuple(at[-1] + (0, 90)), 6, colour, -1, cv2.LINE_AA)
        cv2.putText(image, label, (12, 28 + 26 * row), 0, 0.65, colour, 2, cv2.LINE_AA)
    cv2.imwrite(str(target), image, [cv2.IMWRITE_JPEG_QUALITY, 85])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--side", type=float, default=1.0)
    parser.add_argument("--out", type=Path, default=Path("out/calibration_check"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    simulation = Simulation(
        args.out / "launch.log",
        "people:=false",
        f"seed:={args.seed}",
        f"layout:={layout_with_room(args.out)}",
    )
    node = None
    try:
        rclpy.init()
        node = Calibrator()
        truth: list = []

        def on_truth(msg: Odometry) -> None:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            truth[:] = [(p.x, p.y, 2.0 * math.atan2(q.z, q.w))]

        node.create_subscription(Odometry, "ground_truth/odom", on_truth, 10)
        node.spin_until(
            lambda: node.pose is not None and truth and node.count_publishers("cmd_vel"),
            "the robot never came up",
            180.0,
        )
        ready = time.monotonic() + 20.0  # until Nav2's smoother and monitor are active
        node.spin_until(lambda: time.monotonic() > ready, "waiting", 60.0)
        stops: list = []
        rest = node.rest

        def rest_and_note():
            seen = rest()
            stops.append(truth[0])
            return seen

        node.rest = rest_and_note
        truth_path: list = []
        node.create_subscription(
            Odometry,
            "ground_truth/odom",
            lambda m: truth_path.append((m.pose.pose.position.x, m.pose.pose.position.y)),
            50,
        )
        node.samples.clear()
        start = truth[0]
        for way in (1, -1):
            node.square(args.side, way)
        node.rest()
        true_motion = core.between(start, truth[0])
        result = report(node.stretches, node.samples)
        factors = result["measured"]
        for name, (distance, turn) in (
            ("before", (1.0, 1.0)),
            (
                "after",
                (factors["distance_wheels_over_lidar"], factors["turn_wheels_over_lidar"]),
            ),
        ):
            end = core.replay(node.samples, distance, turn)
            result[f"against_truth_{name}"] = {
                "position_error_m": round(math.dist(end[:2], true_motion[:2]), 3),
                "heading_error_deg": round(
                    abs(math.degrees(core.wrap(end[2] - true_motion[2]))), 1
                ),
            }
        # What each stretch really was: between its own two stops.
        result["stretches"] = [
            {
                "wheels": [round(v, 4) for v in s.wheels],
                "lidar": [round(v, 4) for v in s.lidar],
                "truth": [round(v, 4) for v in core.between(stops[2 * i], stops[2 * i + 1])],
            }
            for i, s in enumerate(node.stretches)
        ]
        after = (factors["distance_wheels_over_lidar"], factors["turn_wheels_over_lidar"])
        real = np.array([core.between(start, (x, y, 0.0))[:2] for x, y in truth_path])
        picture(
            args.out / "paths.jpg",
            [
                ("where the robot really drove", real, (40, 40, 40)),
                ("what the wheels claim", path(node.samples, 1.0, 1.0), (40, 40, 220)),
                ("the same, corrected", path(node.samples, *after), (40, 150, 40)),
            ],
        )
        (args.out / "report.json").write_text(json.dumps(result, indent=2) + "\n")
        for row in result["stretches"]:
            print(row)
        del result["stretches"]
        print(json.dumps(result, indent=2))
    finally:
        leave(node)
        simulation.stop()
    finish(True)
