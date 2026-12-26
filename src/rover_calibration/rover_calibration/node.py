"""Drives a square both ways and says how wrong the wheel odometry is.

    ros2 run rover_calibration calibrate [--side 1.0]

The robot needs `side` metres of free floor ahead and to both sides. It drives through the velocity
smoother and the collision monitor like anything else, and stops at every corner to take a lidar
scan. "Stop" ends it, spoken or typed, as it ends everything. Nothing is
changed: the proposed wheel sizes go to out/calibration/report.yaml.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from rover_calibration import core
from rover_interfaces.msg import VoiceCommand

RADIUS, SEPARATION = 0.075, 0.41  # m, as the robot's description has them
SPEED, TURN = 0.25, 0.5  # m/s, rad/s
LIDAR_AHEAD = 0.05  # m, the lidar's place in front of the middle of the robot


class Stuck(Exception):
    pass


class Calibrator(Node):
    def __init__(self, lidar_ahead: float = LIDAR_AHEAD) -> None:
        super().__init__("calibrate", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self._ahead = lidar_ahead
        self.pose: core.Pose | None = None  # as the wheels have it
        self.samples: list[tuple[float, float, float]] = []  # dt, v, w of the wheels
        self._stamp: float | None = None
        self._scans: list[np.ndarray] = []
        self.stretches: list[core.Stretch] = []
        self._told_to_stop = False
        self._wheels = self.create_publisher(Twist, "cmd_vel_nav", 10)
        self.create_subscription(Odometry, "wheel/odometry", self._on_odometry, 50)
        self.create_subscription(LaserScan, "scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10)

    def _on_command(self, msg: VoiceCommand) -> None:
        self._told_to_stop |= msg.action == VoiceCommand.STOP

    def _on_odometry(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, 2.0 * math.atan2(q.z, q.w))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._stamp is not None:
            twist = msg.twist.twist
            self.samples.append((stamp - self._stamp, twist.linear.x, twist.angular.z))
        self._stamp = stamp

    def _on_scan(self, msg: LaserScan) -> None:
        ranges = np.asarray(msg.ranges)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        good = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < 8.0)
        points = np.column_stack(
            [ranges[good] * np.cos(angles[good]) + self._ahead, ranges[good] * np.sin(angles[good])]
        )
        self._scans.append(points)

    def spin_until(self, done, what: str, timeout: float, speed: tuple | None = None) -> None:
        end = time.monotonic() + timeout
        sent = 0.0
        while not done():
            if self._told_to_stop:
                self.drive(0.0, 0.0)
                raise Stuck("told to stop")
            if time.monotonic() > end:
                self.drive(0.0, 0.0)
                raise Stuck(f"gave up: {what}")
            if speed and time.monotonic() - sent > 0.05:
                self.drive(*speed)
                sent = time.monotonic()
            rclpy.spin_once(self, timeout_sec=0.02)

    def drive(self, linear: float, angular: float) -> None:
        msg = Twist()
        msg.linear.x, msg.angular.z = linear, angular
        self._wheels.publish(msg)

    def rest(self) -> tuple[core.Pose, np.ndarray]:
        """Stands, then returns the wheels' pose and a few scans taken together."""
        self.drive(0.0, 0.0)
        still = time.monotonic() + 1.5
        self.spin_until(lambda: time.monotonic() > still, "stopping", 10.0)
        self._scans.clear()
        self.spin_until(lambda: len(self._scans) >= 3, "no lidar scan", 30.0)
        return self.pose, np.vstack(self._scans[-3:])

    def stretch(self, linear: float, angular: float, amount: float) -> None:
        """One leg (amount in m) or one turn (in rad), measured by wheels and lidar."""
        start, before = self.rest()
        turned = [0.0, start[2]]

        def reached() -> bool:
            turned[0] += core.wrap(self.pose[2] - turned[1])
            turned[1] = self.pose[2]
            if linear:
                return math.dist(start[:2], self.pose[:2]) >= amount - 0.05
            return abs(turned[0]) >= amount - 0.05

        what = "the way is blocked, or there is not enough room"
        self.spin_until(reached, what, 60.0, (linear, angular))
        end, after = self.rest()
        wheels = core.between(start, end)
        # Every other point is enough, and matching all of three scans against three is slow.
        lidar = core.match(before[::2], after[::2], wheels)
        self.stretches.append(core.Stretch(wheels, lidar))
        self.get_logger().info(
            f"wheels {wheels[0]:.3f} m {math.degrees(wheels[2]):.1f} deg, "
            f"lidar {math.hypot(*lidar[:2]):.3f} m {math.degrees(lidar[2]):.1f} deg"
        )

    def square(self, side: float, way: int) -> None:
        """way: 1 turns left at the corners, -1 right."""
        for _ in range(4):
            self.stretch(SPEED, 0.0, side)
            self.stretch(0.0, way * TURN, math.pi / 2)


def report(stretches, samples) -> dict:
    errors = core.fit(stretches)
    lidar = (0.0, 0.0, 0.0)
    for s in stretches:
        lidar = core.compose(lidar, s.lidar)
    ends = {}
    for name, factors in (("before", (1.0, 1.0)), ("after", (errors.distance, errors.turn))):
        end = core.replay(samples, *factors)
        ends[name] = {
            "position_error_m": round(math.dist(end[:2], lidar[:2]), 3),
            "heading_error_deg": round(abs(math.degrees(core.wrap(end[2] - lidar[2]))), 1),
        }
    proposed = core.proposal(errors, RADIUS, SEPARATION)
    return {
        "measured": {
            "distance_wheels_over_lidar": round(errors.distance, 4),
            "turn_wheels_over_lidar": round(errors.turn, 4),
            "drift_rad_per_m": round(errors.drift, 4),
        },
        "now": {"wheel_radius": RADIUS, "wheel_separation": SEPARATION},
        "proposed": {k: round(v, 4) for k, v in proposed.items()},
        "end_of_both_squares": ends,
    }


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(prog="calibrate", description=__doc__.splitlines()[0])
    parser.add_argument("--side", type=float, default=1.0, help="of the square, m")
    parser.add_argument("--out", type=Path, default=Path("out/calibration/report.yaml"))
    args = parser.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])
    rclpy.init()
    node = Calibrator()
    try:
        node.spin_until(lambda: node.pose is not None, "no wheel odometry", 60.0)
        node.samples.clear()
        for way in (1, -1):
            node.square(args.side, way)
        result = report(node.stretches, node.samples)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(yaml.safe_dump(result, sort_keys=False))
        print(yaml.safe_dump(result, sort_keys=False))
    except (Stuck, ValueError) as problem:
        sys.exit(f"calibrate: {problem}")
    finally:
        node.drive(0.0, 0.0)
        rclpy.try_shutdown()
