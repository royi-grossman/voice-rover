"""Record where the robots and the people are, in simulated time, for film_render.

Run it next to any simulation; stop with Ctrl-C. One JSON object per line.
"""

import argparse
import json
import signal
import threading
from pathlib import Path

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

from rover_gazebo import layout as layout_lib
from rover_gazebo.film_chase import yaw_of


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("layout", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--duration", type=float, help="stop after this many simulated seconds")
    args, _ = parser.parse_known_args()
    layout = layout_lib.load(args.layout)
    movers = layout["people"] + layout.get("vehicles", [])
    wanted = {m["name"] for m in movers}

    stop = threading.Event()
    first = []
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w") as out:

        def on_poses(msg: Pose_V):
            stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            poses = {
                p.name: [
                    round(v, 4)
                    for v in (p.position.x, p.position.y, p.position.z, yaw_of(p.orientation))
                ]
                for p in msg.pose
                if p.name in wanted or p.name.startswith("rover")  # rover_1, rover_2 in a fleet
            }
            if not poses or stop.is_set():
                return
            if not first:
                first.append(stamp)
            out.write(json.dumps({"t": round(stamp, 4), "poses": poses}) + "\n")
            if args.duration and stamp - first[0] >= args.duration:
                stop.set()

        node = Node()
        node.subscribe(Pose_V, "/world/warehouse/dynamic_pose/info", on_poses)
        for number in (signal.SIGINT, signal.SIGTERM):
            signal.signal(number, lambda *_: stop.set())
        stop.wait()
        node.unsubscribe("/world/warehouse/dynamic_pose/info")


if __name__ == "__main__":
    main()
