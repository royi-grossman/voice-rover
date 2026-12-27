"""Saves the last minute when the robot knocks against something, a mission fails or somebody says
stop.

The data itself is held by `ros2 bag record --snapshot-mode`, in memory. This node starts it, tells
it when to write, and cuts what it wrote down to the last `seconds` in out/blackbox. A message on
blackbox/save (std_msgs/String, the reason) saves as well.
"""

from __future__ import annotations

import shutil
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosbag2_interfaces.msg import WriteSplitEvent
from rosbag2_interfaces.srv import Snapshot
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from rover_blackbox import core
from rover_interfaces.msg import MissionStatus, VoiceCommand
from rover_replay.core import Recording

LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)
STATIC = QoSProfile(
    depth=20, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)


class BlackBox(Node):
    def __init__(self, start_recorder=None, **kwargs) -> None:
        super().__init__("blackbox", **kwargs)
        self._folder = Path(self.declare_parameter("folder", "out/blackbox").value)
        self._seconds = self.declare_parameter("seconds", 60.0).value
        cache = self.declare_parameter("cache_megabytes", 24).value * 1_000_000
        sim_time = self.declare_parameter("recorder_sim_time", False).value
        # m/s^2. The simulator changes the wheels' speed in steps, which jolt this robot by up to 7.8.
        self._contact = core.Contact(self.declare_parameter("contact_acceleration", 9.0).value)
        self._stall = core.Stall()
        self._trigger = core.Trigger(self.declare_parameter("after", 3.0).value)
        self._latched: dict[str, tuple[str, bytes]] = {}
        self._state = MissionStatus.IDLE
        self._writing = ""  # the reason of the snapshot being written
        self._previous: Path | None = None  # the last snapshot: its messages are no longer held

        ring = self._folder / "ring"
        shutil.rmtree(ring, ignore_errors=True)  # left over from an earlier run
        ring.mkdir(parents=True)
        options = {"make": lambda directory: core.recorder_command(directory, cache, sim_time)}
        if start_recorder:
            options["start"] = start_recorder
        self.recorder = Recording(ring, float("inf"), **options)
        self.recorder.start()

        self._snapshot = self.create_client(Snapshot, f"{core.NODE_NAME}/snapshot")
        self.create_subscription(WriteSplitEvent, "events/write_split", self._on_written, 5)
        # Kept as bytes: only written into the file, never looked at.
        for topic, kind, name, qos in (
            ("map", OccupancyGrid, "nav_msgs/msg/OccupancyGrid", LATCHED),
            ("/tf_static", TFMessage, "tf2_msgs/msg/TFMessage", STATIC),
            ("robot_description", String, "std_msgs/msg/String", LATCHED),
        ):
            key = "/" + topic.lstrip("/")
            self.create_subscription(
                kind,
                topic,
                lambda raw, key=key, name=name: self._latched.__setitem__(key, (name, raw)),
                qos,
                raw=True,
            )
        self.create_subscription(Twist, "cmd_vel", self._on_wheels, 10)
        self.create_subscription(Imu, "imu/data", self._on_imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(MissionStatus, "mission/status", self._on_status, LATCHED)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10)
        self.create_subscription(String, "blackbox/save", lambda m: self.save(m.data), 10)
        self.create_timer(0.2, self._tick)

    def save(self, why: str) -> None:
        if self._trigger.reason(why or "asked", time.monotonic()):
            self.get_logger().info(f"saving in a moment: {why or 'asked'}")

    def _on_wheels(self, msg: Twist) -> None:
        now = time.monotonic()
        self._contact.command(msg.linear.x, now)
        self._stall.command(msg.linear.x, now)

    def _on_scan(self, msg: LaserScan) -> None:
        if self._stall.scan(msg.ranges, time.monotonic()):
            self.save("contact")

    def _on_imu(self, msg: Imu) -> None:
        a = msg.linear_acceleration
        self._contact.imu(a.x, a.y, time.monotonic())

    def _on_status(self, msg: MissionStatus) -> None:
        before, self._state = self._state, msg.state
        if msg.state == MissionStatus.FAILED and before != MissionStatus.FAILED:
            self.save("mission failed")

    def _on_command(self, msg: VoiceCommand) -> None:
        if msg.action == VoiceCommand.STOP and msg.transcript != core.TAKEOVER:
            self.save("stop")

    def _tick(self) -> None:
        if self._contact.felt(time.monotonic()):
            self.save("contact")
        why = self.recorder.check()
        if why:
            self.get_logger().error(f"the black box records nothing any more: {why}")
        if not self._trigger.due(time.monotonic()):
            return
        if not self._snapshot.service_is_ready():
            self.get_logger().error("nothing saved: the recorder does not answer")
            return
        self._writing = self._trigger.why
        self._snapshot.call_async(Snapshot.Request())

    def _on_written(self, msg: WriteSplitEvent) -> None:
        if not msg.node_name.endswith(core.NODE_NAME) or not self._writing:
            return
        why, self._writing = self._writing, ""
        stamp = time.strftime("%Y%m%d-%H%M%S")
        target = self._folder / core.file_name(stamp, why)
        # Reading and writing take a moment; the node goes on listening meanwhile.
        closed = Path(msg.closed_file)
        sources = [*([self._previous] if self._previous else []), closed]
        older, self._previous = self._previous, closed
        threading.Thread(
            target=self._trim, args=(sources, target, dict(self._latched), older)
        ).start()

    def _trim(self, sources: list, target: Path, latched: dict, older: Path | None) -> None:
        try:
            count, seconds = core.trim(sources, target, self._seconds, latched)
            if older:
                older.unlink()
        except (OSError, RuntimeError, ValueError) as error:
            self.get_logger().error(f"nothing saved: {error}")
            return
        self.get_logger().info(f"saved {target}: {count} messages, {seconds:.1f} s")


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = BlackBox()
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.recorder.stop()
        rclpy.try_shutdown()
