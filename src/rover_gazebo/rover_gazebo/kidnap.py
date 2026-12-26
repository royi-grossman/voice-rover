"""Lift the robot and put it somewhere else in the simulated world.

    ros2 run rover_gazebo kidnap X Y YAW

World coordinates. A tool of the simulation like the people driver: it talks to Gazebo only, and
nothing on the robot hears of it.
"""

import argparse
import sys

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node

from rover_gazebo.film_chase import SET_POSE, pose_message


def kidnap(node: Node, x: float, y: float, yaw: float) -> bool:
    message = pose_message("rover", (x, y, 0.01, 0.0, 0.0, yaw))
    for _ in range(5):
        answered, reply = node.request(SET_POSE, message, Pose, Boolean, 2000)
        if answered and reply.data:
            return True
    return False


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("x", type=float)
    parser.add_argument("y", type=float)
    parser.add_argument("yaw", type=float)
    args = parser.parse_args()
    if not kidnap(Node(), args.x, args.y, args.yaw):
        sys.exit("the simulator did not move the robot")


if __name__ == "__main__":
    main()
