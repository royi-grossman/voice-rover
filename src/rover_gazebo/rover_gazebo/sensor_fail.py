"""Make one of the simulated sensors go silent, or bring it back.

    ros2 run rover_gazebo sensor_fail lidar          # silent
    ros2 run rover_gazebo sensor_fail lidar --back

A tool of the simulation: it changes the sensor's update rate in Gazebo, and nothing on the robot
hears of it.
"""

import argparse
import sys

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.double_pb2 import Double
from gz.transport13 import Node

# name: (the sensor's topic in Gazebo, its rate in rover_description/urdf/sensors.xacro)
SENSORS = {
    "lidar": ("/sim/scan", 10.0),
    "depth": ("/sim/camera/depth", 10.0),
    "camera": ("/camera/image_raw", 10.0),
    "imu": ("/sim/imu", 100.0),
}
SILENT = 0.001  # Hz: once in a quarter of an hour. 0 would mean "as fast as possible".


def set_working(node: Node, name: str, working: bool) -> bool:
    topic, rate = SENSORS[name]
    message = Double(data=rate if working else SILENT)
    for _ in range(5):
        answered, reply = node.request(f"{topic}/set_rate", message, Double, Boolean, 2000)
        if answered and reply.data:
            return True
    return False


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("sensor", choices=SENSORS)
    parser.add_argument("--back", action="store_true")
    args = parser.parse_args()
    if not set_working(Node(), args.sensor, args.back):
        sys.exit("the simulator did not change the sensor")


if __name__ == "__main__":
    main()
