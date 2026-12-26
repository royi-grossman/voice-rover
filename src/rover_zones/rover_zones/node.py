"""Turns zones drawn by the operator into the masks of Nav2's keep-out and speed filters."""

from __future__ import annotations

import array

import rclpy
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from rover_zones import core

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
# Filter types of nav2_msgs/CostmapFilterInfo.
KEEPOUT_FILTER, SPEED_PERCENT_FILTER = 0, 1


class ZonesNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("zones", **kwargs)
        self._map_frame = self.declare_parameter("map_frame", "map").value
        # Of the controller's top speed, inside a slow zone.
        percent = self.declare_parameter("slow_percent", 40).value
        self._slow_percent = max(1, min(100, percent))
        self._zones: list[core.Zone] = []
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._say = self.create_publisher(String, "voice/say", 10)
        self._list = self.create_publisher(String, "zones/list", LATCHED)
        self._masks = {
            kind: self.create_publisher(OccupancyGrid, f"zones/{kind}_mask", LATCHED)
            for kind in (core.KEEPOUT, core.SLOW)
        }
        self._info = []
        for kind, filter_type in (
            (core.KEEPOUT, KEEPOUT_FILTER),
            (core.SLOW, SPEED_PERCENT_FILTER),
        ):
            publisher = self.create_publisher(CostmapFilterInfo, f"zones/{kind}_info", LATCHED)
            info = CostmapFilterInfo(
                type=filter_type, filter_mask_topic=self._masks[kind].topic_name
            )
            info.header.frame_id = self._map_frame
            info.base, info.multiplier = 0.0, 1.0  # the mask holds the percentage itself
            publisher.publish(info)
            self._info.append(publisher)
        self.create_subscription(String, "zones/request", self._on_request, 10)
        self._publish()

    def _on_request(self, msg: String) -> None:
        try:
            self._zones = core.apply(self._zones, msg.data, self._robot())
        except core.Refused as why:
            self.get_logger().warning(str(why))
            self._say.publish(String(data=str(why)))
            return
        self.get_logger().info(f"{len(self._zones)} zones: {core.encode(self._zones)}")
        self._publish()

    def _robot(self) -> tuple[float, float] | None:
        try:
            found = self._buffer.lookup_transform(self._map_frame, "base_footprint", Time())
        except TransformException:
            return None
        return found.transform.translation.x, found.transform.translation.y

    def _publish(self) -> None:
        for kind, publisher in self._masks.items():
            if kind == core.KEEPOUT:
                grid, left, bottom = core.keepout_mask(self._zones)
                resolution = core.RESOLUTION
            else:
                grid, left, bottom = core.speed_mask(self._zones, self._slow_percent)
                resolution = core.SPEED_RESOLUTION
            msg = OccupancyGrid()
            msg.header.frame_id = self._map_frame
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.info.resolution = resolution
            msg.info.height, msg.info.width = grid.shape
            msg.info.origin.position.x = left
            msg.info.origin.position.y = bottom
            msg.info.origin.orientation.w = 1.0
            msg.data = array.array("b", grid.tobytes())
            publisher.publish(msg)
        self._list.publish(String(data=core.encode(self._zones)))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ZonesNode()
    executor = EventsExecutor()  # less than half the cost per message, see DESIGN.md
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
