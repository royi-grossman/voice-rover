"""Builds a semantic map of the labelled goods from the tags the robot's camera sees."""

from __future__ import annotations

import copy
import json
import time
from collections import deque

import rclpy
from apriltag_msgs.msg import AprilTagDetectionArray
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from rover_interfaces.msg import PlaceArray, VoiceCommand
from rover_inventory import core

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
START = 2  # rover_interfaces/msg/Place.source: "home" is no landmark to describe things by


class InventoryNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("inventory", **kwargs)
        ids = self.declare_parameter("label_ids", [0]).value
        names = self.declare_parameter("label_names", [""]).value
        self._size = self.declare_parameter("label_size", 0.16).value
        self._margin = self.declare_parameter("min_decision_margin", 30.0).value
        self._range = self.declare_parameter("max_range", 3.5).value
        sightings = self.declare_parameter("min_sightings", 3).value
        self._map_frame = self.declare_parameter("map_frame", "map").value
        self._stock = core.Stock(dict(zip(ids, names, strict=True)), sightings)
        # While a localisation watch says the robot does not know where it is, nothing is listed,
        # and what was listed in the moments before is taken back.
        self._lost = False
        self._earlier: deque = deque(maxlen=4)
        self._camera: CameraInfo | None = None
        self._places: list[tuple[str, float, float]] = []
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._list = self.create_publisher(String, "inventory/list", LATCHED)
        self.create_subscription(
            CameraInfo, "camera/camera_info", self._on_camera, qos_profile_sensor_data
        )
        self.create_subscription(AprilTagDetectionArray, "detections", self._on_detections, 10)
        self._say = self.create_publisher(String, "voice/say", 10)
        self._found = self.create_publisher(String, "inventory/found", 10)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10)
        self.create_subscription(PlaceArray, "places", self._on_places, LATCHED)
        self.create_subscription(Bool, "localisation/lost", self._on_lost, LATCHED)
        self.create_timer(1.0, self._remember)
        self._publish()

    def _remember(self) -> None:
        if not self._lost and self.count_publishers("localisation/lost"):
            self._earlier.append(copy.deepcopy(self._stock))

    def _on_lost(self, msg: Bool) -> None:
        if msg.data and self._earlier:
            self._stock = self._earlier[0]  # as it was 3 to 4 s ago
            self._earlier.clear()
        self._lost = msg.data
        self._publish()

    def _on_camera(self, msg: CameraInfo) -> None:
        self._camera = msg

    def _on_places(self, msg: PlaceArray) -> None:
        self._places = [
            (p.name, p.pose.position.x, p.pose.position.y) for p in msg.places if p.source != START
        ]
        self._publish()

    def _on_command(self, msg: VoiceCommand) -> None:
        if msg.action != VoiceCommand.WHERE or not msg.item:
            return
        said, found = core.answer(msg.item, self._stock.all(), self._places)
        self.get_logger().info(f"where is {msg.item}: {said}")
        self._say.publish(String(data=said))
        self._found.publish(String(data=found))

    def _on_detections(self, msg: AprilTagDetectionArray) -> None:
        if self._camera is None or not msg.detections or self._lost:
            return
        try:
            found = self._buffer.lookup_transform(
                self._map_frame, self._camera.header.frame_id, Time.from_msg(msg.header.stamp)
            )
        except TransformException:
            return
        k = self._camera.k
        position, q = found.transform.translation, found.transform.rotation
        changed = False
        for detection in msg.detections:
            if detection.decision_margin < self._margin:
                continue
            corners = [(c.x, c.y) for c in detection.corners]
            px, py, pz = core.locate(corners, self._size, k[0], k[4], k[2], k[5])
            if not 0.0 < pz <= self._range:
                continue
            # The first two rows of the rotation matrix are all a point on the map needs.
            x = (
                (1 - 2 * (q.y * q.y + q.z * q.z)) * px
                + 2 * (q.x * q.y - q.z * q.w) * py
                + 2 * (q.x * q.z + q.y * q.w) * pz
                + position.x
            )
            y = (
                2 * (q.x * q.y + q.z * q.w) * px
                + (1 - 2 * (q.x * q.x + q.z * q.z)) * py
                + 2 * (q.y * q.z - q.x * q.w) * pz
                + position.y
            )
            changed |= self._stock.see(detection.id, x, y, pz, time.time())
        if changed:
            self._publish()

    def _publish(self) -> None:
        items = [
            {
                "name": i.name,
                "x": round(i.x, 2),
                "y": round(i.y, 2),
                "where": core.nearest(i.x, i.y, self._places),
                "seen": i.seen,
                "sightings": i.sightings,
            }
            for i in self._stock.listed()
        ]
        self._list.publish(String(data=json.dumps(items)))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = InventoryNode()
    executor = EventsExecutor()  # less than half the cost per message, see DESIGN.md
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
