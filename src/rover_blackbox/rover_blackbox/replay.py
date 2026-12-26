"""Plays a saved black box file in RViz: ros2 run rover_blackbox replay FILE [--no-rviz] [--rate R].

On a ROS domain of its own, so that nothing recorded can reach a running robot.
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

DOMAIN = "77"
LATCHED_QOS = """\
/map: {history: keep_last, depth: 1, reliability: reliable, durability: transient_local}
/tf_static: {history: keep_last, depth: 10, reliability: reliable, durability: transient_local}
/robot_description:
  {history: keep_last, depth: 1, reliability: reliable, durability: transient_local}
"""


def commands(file: Path, rviz_config: Path, qos: Path, rate: float, rviz: bool) -> list[list[str]]:
    play = ["ros2", "bag", "play", str(file), "--clock", "50", "--rate", str(rate)]
    play += ["--delay", "3", "--qos-profile-overrides-path", str(qos)]
    show = ["rviz2", "-d", str(rviz_config), "--ros-args", "-p", "use_sim_time:=true"]
    return [show, play] if rviz else [play]


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(prog="replay", description=__doc__.splitlines()[0])
    parser.add_argument("file", type=Path)
    parser.add_argument("--no-rviz", action="store_true")
    parser.add_argument("--rate", type=float, default=1.0)
    args = parser.parse_args((argv or sys.argv)[1:])
    if not args.file.is_file():
        sys.exit(f"replay: there is no file {args.file}")
    config = Path(get_package_share_directory("rover_blackbox")) / "config/blackbox.rviz"
    env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN)
    with tempfile.TemporaryDirectory() as folder:
        qos = Path(folder) / "qos.yaml"
        qos.write_text(LATCHED_QOS)
        running = [
            subprocess.Popen(c, env=env)
            for c in commands(args.file, config, qos, args.rate, not args.no_rviz)
        ]
        try:
            running[0].wait()  # RViz until it is closed, or the playing
        except KeyboardInterrupt:
            pass
        finally:
            for process in running:
                process.terminate()
                process.wait()
