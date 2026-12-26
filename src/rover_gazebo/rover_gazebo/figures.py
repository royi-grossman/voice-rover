"""Let the visible people of the detailed warehouse walk with the bodies that people_driver moves.

Presentation only, for world_quality:=high: it poses parts that neither the lidar nor the physics
know about. Like the people driver it talks to Gazebo over gz-transport and never to ROS.
"""

import argparse
import signal
import threading
from pathlib import Path

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

from rover_gazebo import gait
from rover_gazebo import layout as layout_lib
from rover_gazebo.film_chase import yaw_of
from rover_gazebo.pose_feed import PoseFeed

SET_POSES = "/world/warehouse/set_pose_vector"
RATE = 30.0  # poses per simulated second, the rate of the robot's camera


def part_messages(figure: gait.Figure, t: float, x: float, y: float, yaw: float) -> list[Pose]:
    """The next pose of every part of a figure."""
    result = []
    for part, (rotation, position) in figure.update(t, x, y, yaw).items():
        msg = Pose(name=f"{figure.name}_{part}")
        msg.position.x, msg.position.y, msg.position.z = map(float, position)
        q = msg.orientation
        q.w, q.x, q.y, q.z = gait.quaternion(rotation)
        result.append(msg)
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("layout", type=Path)
    args, _ = parser.parse_known_args()
    figures = {p["name"]: gait.Figure(p["name"]) for p in layout_lib.load(args.layout)["people"]}

    latest = {}
    node = Node()

    def on_poses(msg: Pose_V):
        poses = {
            p.name: (p.position.x, p.position.y, yaw_of(p.orientation))
            for p in msg.pose
            if p.name in figures
        }
        latest["frame"] = (msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, poses)

    feed = PoseFeed(on_poses)

    stop = threading.Event()
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stop.set())

    previous = -1.0
    while not stop.wait(1 / 120):
        t, poses = latest.get("frame", (previous, {}))
        if 0 <= t - previous < 0.9 / RATE:
            continue
        previous = t
        moves = Pose_V()
        for name, pose in poses.items():
            moves.pose.extend(part_messages(figures[name], t, *pose))
        if moves.pose:
            node.request(SET_POSES, moves, Pose_V, Boolean, 200)
    feed.close()


if __name__ == "__main__":
    main()
