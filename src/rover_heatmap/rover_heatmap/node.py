"""Maps where the robot has been and where the lidar saw something move, as occupancy grids."""

from __future__ import annotations

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from rover_heatmap import core

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
PERIOD = 0.5  # s between the scans that are used
TURNING = 0.5  # rad/s; above this the pose of a scan is not good enough to compare


class HeatmapNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("heatmap", **kwargs)
        self._heat = core.Heat()
        self._map_frame = self.declare_parameter("map_frame", "map").value
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._scan: LaserScan | None = None
        self._last: tuple[float, float] | None = None  # time and heading of the last used scan
        self._maps = {
            name: self.create_publisher(OccupancyGrid, f"heatmap/{name}", LATCHED)
            for name in ("robot", "moving")
        }
        self.create_subscription(LaserScan, "scan", self._on_scan, qos_profile_sensor_data)
        self.create_timer(PERIOD, self._use_scan)
        self.create_timer(2.0, self._publish)

    def _on_scan(self, msg: LaserScan) -> None:
        # The oldest one not used yet: by the next tick the transform of its stamp has arrived.
        if self._scan is None:
            self._scan = msg

    def _use_scan(self) -> None:
        scan, self._scan = self._scan, None
        if scan is None:
            return
        try:
            found = self._buffer.lookup_transform(
                self._map_frame, scan.header.frame_id, Time.from_msg(scan.header.stamp)
            )
        except TransformException:
            return
        position, q = found.transform.translation, found.transform.rotation
        yaw = 2.0 * np.arctan2(q.z, q.w)
        now = Time.from_msg(scan.header.stamp).nanoseconds * 1e-9
        last, self._last = self._last, (now, yaw)
        if last is None or not 0.0 < now - last[0] < 5.0:
            return
        elapsed = now - last[0]
        self._heat.add_robot(position.x, position.y, elapsed)
        turned = np.arctan2(np.sin(yaw - last[1]), np.cos(yaw - last[1]))
        if abs(turned) / elapsed > TURNING:
            return
        angles = yaw + scan.angle_min + scan.angle_increment * np.arange(len(scan.ranges))
        self._heat.add_scan(position.x, position.y, angles, np.asarray(scan.ranges, np.float64))

    def _publish(self) -> None:
        # A moving cell needs two scans: single returns are mostly noise.
        for name, heat, floor in (
            ("robot", self._heat.robot, PERIOD / 2),
            ("moving", self._heat.moving, 2.0),
        ):
            values, row, col = core.shade(heat, floor)
            msg = OccupancyGrid()
            msg.header.frame_id = self._map_frame
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.info.resolution = core.HEAT
            msg.info.height, msg.info.width = values.shape
            msg.info.origin.position.x = col * core.HEAT - core.SIZE / 2
            msg.info.origin.position.y = row * core.HEAT - core.SIZE / 2
            msg.info.origin.orientation.w = 1.0
            msg.data = values.ravel().tolist()
            self._maps[name].publish(msg)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = HeatmapNode()
    executor = EventsExecutor()  # less than half the cost per message, see DESIGN.md
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
