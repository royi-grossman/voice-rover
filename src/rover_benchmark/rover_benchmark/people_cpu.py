"""Processor time of the whole people node, fed with a recording at the speed of the real world.

    ros2 bag record -s mcap --use-sim-time -o out/people_bag /camera/image_raw \\
        /camera/camera_info /camera/points /scan /tf /tf_static /clock      # during a people_check
    ROS_DOMAIN_ID=40 ros2 run rover_benchmark people_cpu out/people_bag

people_check reports the same per simulated second, but in a simulation that runs at a tenth of
real time the node's idle work counts ten times. The recording has to be 30 s long; nothing else
should be running.
"""

import argparse
import signal
import subprocess
import time
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from rover_benchmark.people_check import cpu_seconds

SECONDS = 25.0


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    args = parser.parse_args()
    executable = Path(get_package_prefix("rover_people")) / "lib/rover_people/people_node"
    config = Path(get_package_share_directory("rover_people")) / "config/people.yaml"
    options = ["--ros-args", "--params-file", str(config), "-p", "use_sim_time:=true"]
    node = subprocess.Popen(["python3", str(executable), *options])
    time.sleep(6.0)  # loading the network does not count
    player = subprocess.Popen(
        ["ros2", "bag", "play", str(args.bag), "--disable-keyboard-controls"],
        stdout=subprocess.DEVNULL,
    )
    try:
        time.sleep(4.0)
        begin, used = time.monotonic(), cpu_seconds(str(executable))
        time.sleep(SECONDS)
        if player.poll() is not None:
            raise SystemExit("the recording is too short")
        cores = (cpu_seconds(str(executable)) - used) / (time.monotonic() - begin)
        print(f"people node: {cores:.2f} cores")
    finally:
        for process in (player, node):
            process.send_signal(signal.SIGINT)
            process.wait(timeout=10)
