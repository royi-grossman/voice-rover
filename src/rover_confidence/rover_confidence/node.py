"""Says how sure the robot is of its position, and drives slower when it is not.

/people/tracks carries the robot's pose at the time of a camera image; the lidar scan of that
moment is laid on the map from there. The fit goes out on localization/confidence (std_msgs/Float32)
and /diagnostics. While unsure, Nav2 is limited to SLOW percent of its top speed. When
rover_relocalise has lost the robot and found it again on the old map, the doubt is over.
"""

from __future__ import annotations

import math
from collections import deque

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String

from rover_confidence import core
from rover_interfaces.msg import PersonArray

LATCHED = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)
LIDAR_AHEAD = 0.05  # m before the middle of the robot
SLOW = 30.0  # percent of the top speed while unsure
MINE = "confidence"  # frame_id of this node's speed limits, to tell them from others


def stamp_of(raw: bytes) -> float:
    """The stamp of a serialized message that begins with a header."""
    order = "little" if raw[1] == 1 else "big"
    return int.from_bytes(raw[4:8], order, signed=True) + int.from_bytes(raw[8:12], order) * 1e-9


class Confidence(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("confidence", **kwargs)
        self._doubt = core.Doubt()
        self._was_unsure = False  # a map that fits again is no proof that the position is right
        self._map: tuple | None = None
        self._scans: deque[bytes] = deque(maxlen=12)
        self._others: SpeedLimit | None = None  # the last limit somebody else set
        self._lost = False  # rover_relocalise's word, which speaks for itself
        self._value = self.create_publisher(Float32, "localization/confidence", 10)
        self._diagnostics = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self._limit = self.create_publisher(SpeedLimit, "speed_limit", 10)
        self._say = self.create_publisher(String, "voice/say", 10)
        self.create_subscription(SpeedLimit, "speed_limit", self._on_limit, 10)
        self.create_subscription(OccupancyGrid, "map", self._on_map, LATCHED)
        self.create_subscription(
            LaserScan,
            "scan",
            lambda raw: self._scans.append(raw),
            qos_profile_sensor_data,
            raw=True,
        )
        self.create_subscription(PersonArray, "people/tracks", self._on_pose, 10)
        self.create_subscription(Bool, "localisation/lost", self._on_lost, LATCHED)
        self._turn = 0

    def _on_map(self, msg: OccupancyGrid) -> None:
        cells = np.asarray(msg.data, np.int8).reshape(msg.info.height, msg.info.width)
        origin = (msg.info.origin.position.x, msg.info.origin.position.y)
        self._map = (cells, core.obstacles(cells), origin, msg.info.resolution)

    def _on_limit(self, msg: SpeedLimit) -> None:
        if msg.header.frame_id != MINE:
            self._others = msg

    def _on_lost(self, msg: Bool) -> None:
        found = self._lost and not msg.data
        self._lost = msg.data
        if not found:
            return
        if self._doubt.unsure:
            self._lift_limit()
        self._doubt, self._was_unsure = core.Doubt(), False

    def _lift_limit(self) -> None:
        other = self._others
        self._publish_limit(
            other.speed_limit if other else 0.0,  # 0: no limit
            percentage=other.percentage if other else True,
        )

    def _on_pose(self, msg: PersonArray) -> None:
        self._turn += 1
        if self._turn % 3 or self._map is None or not self._scans:  # about twice a second
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        raw = min(self._scans, key=lambda r: abs(stamp_of(r) - stamp))
        if abs(stamp_of(raw) - stamp) > 0.1:
            return
        scan = deserialize_message(raw, LaserScan)
        ranges = np.asarray(scan.ranges)
        good = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < core.RANGE)
        q = msg.robot.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment + yaw
        at = msg.robot.position
        points = np.column_stack(
            [
                at.x + LIDAR_AHEAD * math.cos(yaw) + ranges[good] * np.cos(angles[good]),
                at.y + LIDAR_AHEAD * math.sin(yaw) + ranges[good] * np.sin(angles[good]),
            ]
        )
        cells, near, origin, resolution = self._map
        self.judge(core.fit(cells, near, origin, resolution, points))

    def judge(self, value: float | None) -> None:
        changed = self._doubt.look(value)
        self._was_unsure |= self._doubt.unsure
        if value is not None:
            self._value.publish(Float32(data=value))
            self._report(value)
        if not changed:
            return
        if self._doubt.unsure:
            self._publish_limit(SLOW, percentage=True)
            if not self._lost:
                self._say.publish(String(data="I'm not sure where I am. I'll go slowly."))
        else:
            self._lift_limit()
            if not self._lost:
                self._say.publish(
                    String(data="The map fits again, but my position may still be wrong.")
                )
        self.get_logger().info(f"unsure: {self._doubt.unsure}")

    def _publish_limit(self, limit: float, percentage: bool) -> None:
        msg = SpeedLimit(speed_limit=float(limit), percentage=percentage)
        msg.header.frame_id = MINE
        msg.header.stamp = self.get_clock().now().to_msg()
        self._limit.publish(msg)

    def _report(self, value: float) -> None:
        unsure = self._doubt.unsure
        status = DiagnosticStatus(
            level=DiagnosticStatus.WARN if self._was_unsure else DiagnosticStatus.OK,
            name="confidence: Localisation",
            message="not sure where I am"
            if unsure
            else "was unsure: the position may still be wrong"
            if self._was_unsure
            else "the lidar fits the map",
            hardware_id="voice-rover (simulated)",
            values=[KeyValue(key="scan fit", value=f"{value:.2f}")],
        )
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = self.get_clock().now().to_msg()
        self._diagnostics.publish(msg)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Confidence()
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
