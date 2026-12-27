"""When to save, and cutting a snapshot down to the last minute. No ROS graph in here."""

from __future__ import annotations

import math
from collections import deque
from collections.abc import Iterable, Sequence
from pathlib import Path

import numpy as np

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


class Contact:
    """A knock: more horizontal acceleration than driving takes, while the command was steady.

    Braking, starting and reversing give short spikes as large as a light knock, but only together
    with a change of the commanded speed. The command can arrive just after the spike it explains,
    so a spike is judged a moment later.
    """

    STEADY = 0.15  # m/s the commanded speed may have changed around the spike
    BEFORE, AFTER = 0.4, 0.2  # s

    def __init__(self, threshold: float) -> None:
        self.threshold = threshold  # m/s^2
        self._commands: deque[tuple[float, float]] = deque()
        self._spike: float | None = None

    def command(self, speed: float, now: float) -> None:
        self._commands.append((now, speed))
        while self._commands[0][0] < now - 2.0:
            self._commands.popleft()

    def imu(self, x: float, y: float, now: float) -> None:
        if self._spike is None and math.hypot(x, y) > self.threshold:
            self._spike = now

    def felt(self, now: float) -> bool:
        """Asked every now and then: whether a spike has turned out to be a knock."""
        if self._spike is None or now < self._spike + self.AFTER:
            return False
        at, self._spike = self._spike, None
        around = [(t, v) for t, v in self._commands if at - self.BEFORE <= t <= at + self.AFTER]
        if not around:
            # Silence: the motor controller stops the wheels, which jolts like a knock.
            return not any(abs(v) > self.STEADY for t, v in self._commands if at - 1.5 <= t < at)
        speeds = [v for _, v in around]
        if around[0][0] > at - self.BEFORE / 2 or around[-1][0] < at - self.BEFORE / 4:
            speeds.append(0.0)  # the commands have only just begun, or have just ended
        return max(speeds) - min(speeds) <= self.STEADY


class Stall:
    """Pushing against something: told to drive, and the lidar's picture does not change.

    The wheels may spin on against an obstacle, so their odometry cannot tell. This also feels what
    the lidar does not see, a pallet at its foot say.
    """

    SPEED = 0.25  # m/s commanded, forwards or back, all the while
    SPAN = 1.0  # s between the two scans compared
    STILL = 0.05  # m: nine beams in ten changed by less, where driving moves them by 0.25

    def __init__(self) -> None:
        self._commands: deque[tuple[float, float]] = deque()
        self._scans: deque[tuple[float, np.ndarray]] = deque()

    def command(self, speed: float, now: float) -> None:
        self._commands.append((now, speed))
        while self._commands[0][0] < now - 2 * self.SPAN:
            self._commands.popleft()

    def scan(self, ranges: Sequence[float], now: float) -> bool:
        """True if the robot has been pushing for the last second."""
        self._scans.append((now, np.asarray(ranges, np.float32)))
        while len(self._scans) > 1 and self._scans[1][0] <= now - self.SPAN:
            self._scans.popleft()
        then, before = self._scans[0]
        if now - then < self.SPAN:
            return False
        speeds = [v for t, v in self._commands if t >= then]
        steady = len(speeds) > 5 and (min(speeds) >= self.SPEED or max(speeds) <= -self.SPEED)
        if not steady:
            return False
        after = self._scans[-1][1]
        both = np.isfinite(before) & np.isfinite(after)
        return bool(
            both.sum() > 30 and np.percentile(np.abs(after[both] - before[both]), 90) < self.STILL
        )


# rover_teleop ends what the robot is doing with a "stop" of its own when somebody takes the
# wheel: nothing has happened that would be worth keeping.
TAKEOVER = "manual driving"


class Trigger:
    """Waits a moment after a reason to save, so that the aftermath is in the file too."""

    def __init__(self, after: float = 3.0, quiet: float = 20.0) -> None:
        self.after, self.quiet = after, quiet
        self._due: float | None = None
        self._saved: dict[str, float] = {}
        self.why = ""

    def reason(self, why: str, now: float) -> bool:
        """True if this starts a new snapshot. Reasons close together belong to one file, and the
        same reason does not save again within the quiet time."""
        if self._due is not None or now - self._saved.get(why, -math.inf) < self.quiet:
            return False
        self.why, self._due = why, now + self.after
        return True

    def due(self, now: float) -> bool:
        if self._due is None or now < self._due:
            return False
        self._due, self._saved[self.why] = None, now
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
    sources: Sequence[Path],
    target: Path,
    seconds: float,
    latched: dict[str, tuple[str, bytes]],
) -> tuple[int, float]:
    """Writes the last `seconds` of the snapshots `sources` (oldest first: the recorder empties its
    ring with every one) to `target`, with the latched messages in
    front. Returns how many messages and how many seconds the file holds."""
    import rosbag2_py

    converter = rosbag2_py.ConverterOptions("", "")
    topics, messages = {}, []
    for source in sources:
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(source), storage_id="mcap"), converter)
        topics.update({t.name: t for t in reader.get_all_topics_and_types()})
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
