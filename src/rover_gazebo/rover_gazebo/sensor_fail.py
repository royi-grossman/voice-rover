"""Make one of the simulated sensors go silent, or bring it back.

    ros2 run rover_gazebo sensor_fail lidar          # silent
    ros2 run rover_gazebo sensor_fail lidar --back

A tool of the simulation: it changes the sensor's update rate in Gazebo, and nothing on the robot
hears of it.
"""

import argparse
import subprocess
import sys

# name: (the sensor's topic in Gazebo, its rate in rover_description/urdf/sensors.xacro)
SENSORS = {
    "lidar": ("/sim/scan_front", 10.0),  # one of the two is enough: without it there is no /scan
    "depth": ("/sim/camera/depth", 10.0),
    "camera": ("/camera/image_raw", 10.0),
    "imu": ("/sim/imu", 100.0),
}
# Hz. Gazebo plans the next update when the last one is made, also while the rate is low: brought
# back, the sensor is heard again after up to 1 / SILENT seconds. 0 means "as fast as possible".
SILENT = 0.04


def command(name: str, working: bool) -> list[str]:
    topic, rate = SENSORS[name]
    return [
        "gz", "service", "-s", f"{topic}/set_rate", "--timeout", "3000",
        "--reqtype", "gz.msgs.Double", "--reptype", "gz.msgs.Empty",
        "--req", f"data: {rate if working else SILENT}",
    ]  # fmt: skip


def set_working(name: str, working: bool) -> bool:
    """Through the gz program: the Python binding reports this service, whose answer is empty, as
    failed."""
    done = subprocess.run(command(name, working), capture_output=True, text=True, check=False)
    said = done.stdout + done.stderr
    return done.returncode == 0 and "timed out" not in said and "rror" not in said


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("sensor", choices=SENSORS)
    parser.add_argument("--back", action="store_true")
    args = parser.parse_args()
    if not set_working(args.sensor, args.back):
        sys.exit("the simulator did not change the sensor")


if __name__ == "__main__":
    main()
