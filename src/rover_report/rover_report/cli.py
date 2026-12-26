"""Monitor: turns a recording of the robot (Replay or black box) into a page and a picture."""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from rover_report import core, render

TOPICS = {
    "/tf",
    "/tf_static",
    "/map",
    "/people/tracks",
    "/mission/status",
    "/voice/command",
    "/voice/say",
}
# rover_interfaces/msg/VoiceCommand
STOP = 3
ORDERS = {1, 2, 9, 10, 11, 12, 20}  # go, explore, home, patrol, charge, follow, deliver


def seconds(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def planar(transform) -> tuple[float, float, float]:
    t, q = transform.translation, transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return t.x, t.y, yaw


def messages(path: Path):
    """(topic, message, recording time in s) of the topics used here."""
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
             if t.name in TOPICS}  # fmt: skip
    while reader.has_next():
        topic, data, at = reader.read_next()
        if topic in types:
            yield topic, deserialize_message(data, types[topic]), at * 1e-9


def read(path: Path):
    """The run, and its last map as (grid, resolution, origin) or None."""
    run, grid = core.Run(), None
    correction = (0.0, 0.0, 0.0)  # map -> odom
    clock: list[tuple[float, float]] = []  # recording time, robot time: for what has no stamp
    loose: list[tuple[float, str, str]] = []
    for topic, msg, at in messages(path):
        if topic in ("/tf", "/tf_static"):
            for t in msg.transforms:
                if t.header.frame_id == "map" and t.child_frame_id == "odom":
                    correction = planar(t.transform)
                elif t.header.frame_id == "odom" and t.child_frame_id == "base_footprint":
                    cx, cy, yaw = correction
                    x, y, _ = planar(t.transform)
                    stamp = seconds(t.header.stamp)
                    run.poses.append(
                        (
                            stamp,
                            cx + math.cos(yaw) * x - math.sin(yaw) * y,
                            cy + math.sin(yaw) * x + math.cos(yaw) * y,
                        )
                    )
                    clock.append((at, stamp))
        elif topic == "/map":
            info = msg.info
            cells = np.array(msg.data, np.int8).reshape(info.height, info.width)
            grid = (cells, info.resolution, (info.origin.position.x, info.origin.position.y))
        elif topic == "/people/tracks":
            seen = [
                (p.pose.pose.position.x, p.pose.pose.position.y)
                for p in msg.people
                if p.unseen == 0
            ]
            run.people.append((seconds(msg.header.stamp), seen))
        elif topic == "/mission/status":
            run.status.append((seconds(msg.header.stamp), msg.state, msg.place))
        elif topic == "/voice/command":
            stamp = seconds(msg.header.stamp)
            if msg.action == STOP:
                run.stops.append(stamp)
            elif msg.action in ORDERS:
                run.orders.append(stamp)
            loose.append((at, "operator", msg.transcript))
        elif topic == "/voice/say":
            loose.append((at, "robot", msg.data))
    run.poses.sort()
    run.status.sort()
    if clock:
        recorded, robot = zip(*clock, strict=True)
        run.words = [(float(np.interp(at, recorded, robot)), who, text) for at, who, text in loose]
    return run, grid


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path, help="an .mcap file or a recording's folder")
    parser.add_argument("--out", type=Path, help="default: next to the recording")
    args = parser.parse_args()
    run, grid = read(args.recording)
    if not run.poses:
        raise SystemExit(f"{args.recording}: no position of the robot in it")
    name = args.recording.stem
    out = args.out or args.recording.parent / f"{name}-report"
    out.mkdir(parents=True, exist_ok=True)
    picture = render.map_picture(*grid, run) if grid else None
    (out / "report.html").write_text(render.page(name, run, picture))
    if picture:
        render.summary_picture(run, picture).save(out / "summary.png")
    print(f"written: {out / 'report.html'}")
