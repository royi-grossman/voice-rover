"""Move the chase camera behind the robot while the simulation runs.

Film equipment, not part of the robot: like the people driver it reads true poses over
gz-transport only, so nothing of them reaches ROS.
"""

import argparse
import math
import signal
import threading
from pathlib import Path

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

from rover_gazebo import cameras
from rover_gazebo import layout as layout_lib

SET_POSE = "/world/warehouse/set_pose"


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pose_message(name: str, pose) -> Pose:
    """A gz Pose from (x, y, z, roll, pitch, yaw)."""
    x, y, z, roll, pitch, yaw = pose
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    msg = Pose(name=name)
    msg.position.x, msg.position.y, msg.position.z = x, y, z
    msg.orientation.w = cr * cp * cy + sr * sp * sy
    msg.orientation.x = sr * cp * cy - cr * sp * sy
    msg.orientation.y = cr * sp * cy + sr * cp * sy
    msg.orientation.z = cr * cp * sy - sr * sp * cy
    return msg


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("layout", type=Path)
    parser.add_argument("--film", type=Path, help="film.yaml, default: next to the layout")
    parser.add_argument("--camera", default="chase", choices=("chase", cameras.LIVE))
    args, _ = parser.parse_known_args()
    film = cameras.load(args.film or args.layout.with_name("film.yaml"))
    chase = cameras.Chase(cameras.settings(args.camera, film)[0], layout_lib.load(args.layout))

    latest = {}
    node = Node()

    def on_poses(msg: Pose_V):
        for pose in msg.pose:
            if pose.name == "rover":
                stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
                latest["rover"] = (
                    stamp,
                    pose.position.x,
                    pose.position.y,
                    yaw_of(pose.orientation),
                )

    node.subscribe(Pose_V, "/world/warehouse/dynamic_pose/info", on_poses)

    stop = threading.Event()
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stop.set())

    previous = None
    while not stop.wait(1 / 60):
        if "rover" not in latest:
            continue
        stamp, x, y, yaw = latest["rover"]
        dt = 0.0 if previous is None else stamp - previous
        if previous is not None and dt <= 0:
            continue
        previous = stamp
        pose = chase.update(x, y, yaw, dt)
        node.request(SET_POSE, pose_message(f"film_{args.camera}", pose), Pose, Boolean, 200)


if __name__ == "__main__":
    main()
