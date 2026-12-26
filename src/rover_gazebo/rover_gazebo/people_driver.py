"""Walk the simulated people along their routes, and drive the vehicles.

This is part of the simulator, not of the robot: it talks to Gazebo over gz-transport only, so the
true poses it needs never appear on a ROS topic.
"""

import argparse
import math
import signal
import threading
from pathlib import Path

from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node

from rover_gazebo import layout as layout_lib
from rover_gazebo import vehicles
from rover_gazebo.pose_feed import PoseFeed

PERIOD = 0.1
COURTESY_DISTANCE = 0.9  # people stop rather than walk into a robot in front of them
ARRIVAL_DISTANCE = 0.25


class Walker:
    """Steers one person or vehicle back and forth along a list of waypoints."""

    def __init__(self, route, speed, courtesy=COURTESY_DISTANCE, sweeps=False):
        """`sweeps`: longer than wide, so it must not turn on the spot next to the robot either."""
        self.route = [tuple(p) for p in route]
        self.speed = speed
        self.courtesy = courtesy
        self.sweeps = sweeps
        self.target = 1
        self.step = 1

    def command(self, x, y, yaw, robot=None) -> tuple[float, float]:
        """Forward and turn velocity for the current pose, robot as (x, y) if known."""
        tx, ty = self.route[self.target]
        if math.hypot(tx - x, ty - y) < ARRIVAL_DISTANCE:
            if not 0 <= self.target + self.step < len(self.route):
                self.step = -self.step
            self.target += self.step
            tx, ty = self.route[self.target]

        error = math.remainder(math.atan2(ty - y, tx - x) - yaw, math.tau)
        turn = max(-2.5, min(2.5, 3.0 * error))
        forward = self.speed if abs(error) < 0.5 else 0.0
        if robot is not None:
            rx, ry = robot[0] - x, robot[1] - y
            ahead = math.cos(yaw) * rx + math.sin(yaw) * ry > 0
            near = math.hypot(rx, ry) < self.courtesy
            if near and ahead:
                forward = 0.0
            if near and self.sweeps and (ahead or forward == 0.0):
                turn = 0.0
        return forward, turn


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("layout", type=Path)
    args, _ = parser.parse_known_args()
    layout = layout_lib.load(args.layout)

    # Somebody with speed 0 is left alone, so that a benchmark can move them.
    walkers = {p["name"]: Walker(p["route"], p["speed"]) for p in layout["people"] if p["speed"]}
    for v in layout.get("vehicles", []):
        courtesy = vehicles.courtesy_distance(v)
        walkers[v["name"]] = Walker(v["route"], v["speed"], courtesy, sweeps=True)
    poses = {}
    node = Node()

    def on_poses(msg):
        for pose in msg.pose:
            if pose.name in walkers or pose.name.startswith("rover"):
                q = pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                poses[pose.name] = (pose.position.x, pose.position.y, yaw)

    feed = PoseFeed(on_poses)
    publishers = {name: node.advertise(f"/model/{name}/cmd_vel", Twist) for name in walkers}

    stop = threading.Event()
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stop.set())

    while not stop.wait(PERIOD):
        robots = [p[:2] for name, p in poses.copy().items() if name.startswith("rover")]
        for name, walker in walkers.items():
            if name not in poses:
                continue
            msg = Twist()
            x, y, yaw = poses[name]
            nearest = min(robots, key=lambda r: math.dist(r, (x, y)), default=None)
            msg.linear.x, msg.angular.z = walker.command(x, y, yaw, nearest)
            publishers[name].publish(msg)
    feed.close()
