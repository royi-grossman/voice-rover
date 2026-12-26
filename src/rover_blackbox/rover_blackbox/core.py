"""When to save, and cutting a snapshot down to the last minute. No ROS graph in here."""

from __future__ import annotations

import math
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path

# The recorder keeps these in its ring. The map and the fixed transforms are published once or
# rarely and would drop out of it: the node adds the latest ones when it saves.
RING = (
    "/scan",
    "/imu/data",
    "/odometry/filtered",
    "/wheel/odometry",
    "/tf",
    "/plan",
    "/cmd_vel",
    "/cmd_vel_nav",
    "/collision_monitor_state",
    "/voice/command",
    "/voice/say",
    "/mission/status",
    "/places",
    "/people/tracks",
    "/battery_state",
    "/diagnostics",
)
LATCHED = ("/map", "/tf_static", "/robot_description")
NODE_NAME = "blackbox_recorder"


def recorder_command(directory: Path, cache_bytes: int, sim_time: bool) -> list[str]:
    return [
        "ros2",
        "bag",
        "record",
        "--storage",
        "mcap",
        "--output",
        str(directory),
        "--snapshot-mode",
        "--max-cache-size",
        str(cache_bytes),
        "--node-name",
        NODE_NAME,
        "--disable-keyboard-controls",
        *(["--use-sim-time"] if sim_time else []),
        *RING,
    ]


@dataclass
class Contact:
    """A knock, as the IMU feels it: far more horizontal acceleration than driving ever takes."""

    threshold: float  # m/s^2

    def felt(self, x: float, y: float) -> bool:
        return math.hypot(x, y) > self.threshold


class Trigger:
    """Waits a moment after a reason to save, so that the aftermath is in the file too."""

    def __init__(self, after: float = 3.0, quiet: float = 20.0) -> None:
        self.after, self.quiet = after, quiet
        self._due: float | None = None
        self._free = -math.inf
        self.why = ""

    def reason(self, why: str, now: float) -> bool:
        """True if this starts a new snapshot. Reasons close together belong to one."""
        if self._due is not None or now < self._free:
            return False
        self.why, self._due = why, now + self.after
        return True

    def due(self, now: float) -> bool:
        if self._due is None or now < self._due:
            return False
        self._due, self._free = None, now + self.quiet
        return True


def last(messages: Iterable[tuple[str, bytes, int]], seconds: float) -> list:
    """The messages (topic, data, nanoseconds) of the final `seconds`, oldest first."""
    ordered = sorted(messages, key=lambda m: m[2])
    if not ordered:
        return []
    start = ordered[-1][2] - int(seconds * 1e9)
    return [m for m in ordered if m[2] >= start]


def file_name(stamp: str, why: str) -> str:
    return f"{stamp}-{why.replace(' ', '-')}.mcap"


def trim(
    source: Path,
    target: Path,
    seconds: float,
    latched: dict[str, tuple[str, bytes]],
) -> tuple[int, float]:
    """Writes the last `seconds` of the snapshot `source` to `target`, with the latched messages in
    front. Returns how many messages and how many seconds the file holds."""
    import rosbag2_py

    reader = rosbag2_py.SequentialReader()
    converter = rosbag2_py.ConverterOptions("", "")
    reader.open(rosbag2_py.StorageOptions(uri=str(source), storage_id="mcap"), converter)
    topics = {t.name: t for t in reader.get_all_topics_and_types()}
    messages = []
    while reader.has_next():
        messages.append(reader.read_next())
    messages = last(messages, seconds)
    if not messages:
        raise ValueError("the snapshot is empty")

    folder = target.with_suffix(".part")
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(folder), storage_id="mcap"), converter)
    number = 0
    for name, (kind, _) in latched.items():
        writer.create_topic(rosbag2_py.TopicMetadata(number, name, kind, "cdr"))
        number += 1
    for name in sorted({m[0] for m in messages}):
        writer.create_topic(rosbag2_py.TopicMetadata(number, name, topics[name].type, "cdr"))
        number += 1
    start = messages[0][2]
    for name, (_, data) in latched.items():
        writer.write(name, data, start)
    for name, data, stamp in messages:
        writer.write(name, data, stamp)
    del writer  # closes the file and writes its index
    next(folder.glob("*.mcap")).replace(target)
    for leftover in folder.iterdir():
        leftover.unlink()
    folder.rmdir()
    return len(messages) + len(latched), (messages[-1][2] - start) * 1e-9
