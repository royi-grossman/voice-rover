"""Puts boxes where somebody wants them on the pick-up table, by hand so to speak.

This is part of the simulator, not of the robot. It talks to Gazebo over gz-transport and to the
operator console over two topics, `sim/place_box` and `sim/boxes`. No program of the robot may listen
to them: it has to find the boxes with its camera. A test enforces this.
"""

import argparse
import math
import threading
from pathlib import Path

import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from rover_gazebo import layout as layout_lib
from rover_interfaces.msg import BoxSpot, BoxSpots

ALONG_MAX = 0.29  # m
INSET = (0.065, 0.11)  # m: near enough to the edge for the arm, and for the camera to see
APART = 0.16  # m between the middles of two boxes: room for the fingers
RESTING = 0.02  # m above the table or the floor within which a box stands on it


class Table:
    """Converts between places on the table and in the building, and knows what is allowed."""

    def __init__(self, box: layout_lib.Box):
        self.box = box

    def world(self, along: float, inset: float) -> tuple[float, float]:
        ahead = self.box.size_x / 2 - inset
        c, s = math.cos(self.box.yaw), math.sin(self.box.yaw)
        return self.box.x + ahead * c - along * s, self.box.y + ahead * s + along * c

    def spot(self, x: float, y: float) -> tuple[float, float]:
        dx, dy = x - self.box.x, y - self.box.y
        c, s = math.cos(self.box.yaw), math.sin(self.box.yaw)
        return -s * dx + c * dy, self.box.size_x / 2 - (c * dx + s * dy)

    def holds(self, x: float, y: float, underside: float) -> bool:
        along, inset = self.spot(x, y)
        on_top = abs(underside - self.box.size_z) < RESTING
        return on_top and abs(along) < self.box.size_y / 2 and 0 < inset < self.box.size_x

    def refusal(self, along: float, inset: float, others: list[tuple[float, float]]) -> str:
        """Why a box must not stand there; empty if it may."""
        numbers = (along, inset)
        inside = abs(along) <= ALONG_MAX + 1e-4 and INSET[0] - 1e-4 <= inset <= INSET[1] + 1e-4
        if not all(map(math.isfinite, numbers)) or not inside:
            return "Too close to the edge or too far back for the arm."
        if any(math.hypot(along - a, inset - i) < APART for a, i in others):
            return "Too close to another box: the fingers need room."
        return ""


class BoxPlacer(Node):
    def __init__(self, layout: dict):
        super().__init__("box_placer")
        (table,) = layout_lib.stations(layout)
        self.table = Table(table)
        self.names = {i["name"].replace(" ", "_"): i["name"] for i in layout["items"]}
        self.lock = threading.Lock()  # gz-transport calls back from a thread of its own
        self.poses = {}  # name: x, y, height of the underside, yaw
        self.refused = ""
        self.shown = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(BoxSpots, "sim/boxes", latched)
        self.create_subscription(BoxSpot, "sim/place_box", self.on_wish, 10)
        self.create_timer(0.5, self.publish)
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, "/world/warehouse/dynamic_pose/info", self.on_poses)

    def on_poses(self, msg: Pose_V) -> None:
        for p in msg.pose:
            if p.name in self.names:
                q = p.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                underside = p.position.z - layout_lib.ITEM_SIZE[2] / 2
                with self.lock:
                    self.poses[self.names[p.name]] = (p.position.x, p.position.y, underside, yaw)

    def on_wish(self, wish: BoxSpot) -> None:
        self.refused = self.place(wish)
        self.get_logger().info(self.refused or f"put the {wish.item} somewhere else")
        self.publish(force=True)

    def place(self, wish: BoxSpot) -> str:
        """Moves the box. Returns why not, or nothing."""
        with self.lock:
            poses = dict(self.poses)
        if wish.item not in poses:
            return f"There is no {wish.item}."
        x, y, underside, _ = poses[wish.item]
        if not self.table.holds(x, y, underside) and underside > RESTING:
            return f"The robot has the {wish.item}."
        others = [
            self.table.spot(ox, oy)
            for name, (ox, oy, oz, _) in poses.items()
            if name != wish.item and self.table.holds(ox, oy, oz)
        ]
        refusal = self.table.refusal(wish.along, wish.inset, others)
        if refusal:
            return refusal
        turn = wish.turn if math.isfinite(wish.turn) else 0.0
        yaw = self.table.box.yaw + turn
        pose = Pose(name=wish.item.replace(" ", "_"))
        pose.position.x, pose.position.y = self.table.world(wish.along, wish.inset)
        pose.position.z = self.table.box.size_z + layout_lib.ITEM_SIZE[2] / 2 + 0.002
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        ok, reply = self.gz.request("/world/warehouse/set_pose", pose, Pose, Boolean, 2000)
        if not (ok and reply.data):
            return "The simulator did not move it."
        with self.lock:  # until the simulator reports it
            self.poses[wish.item] = (pose.position.x, pose.position.y, self.table.box.size_z, yaw)
        return ""

    def spots(self) -> list[BoxSpot]:
        with self.lock:
            poses = sorted(self.poses.items())
        result = []
        for name, (x, y, underside, yaw) in poses:
            along, inset = self.table.spot(x, y)
            turn = math.remainder(yaw - self.table.box.yaw, math.pi / 2)  # all sides are the same
            on_table = self.table.holds(x, y, underside)
            result.append(
                BoxSpot(
                    item=name,
                    on_table=on_table,
                    along=round(along, 3) if on_table else 0.0,
                    inset=round(inset, 3) if on_table else 0.0,
                    turn=round(turn, 2) if on_table else 0.0,
                )
            )
        return result

    def publish(self, force: bool = False) -> None:
        spots = self.spots()
        if not spots or (spots == self.shown and not force):
            return
        self.shown = spots
        self.publisher.publish(
            BoxSpots(
                boxes=spots,
                width=self.table.box.size_y,
                depth=self.table.box.size_x,
                box_size=layout_lib.ITEM_SIZE[0],
                along_max=ALONG_MAX,
                inset_min=INSET[0],
                inset_max=INSET[1],
                refused=self.refused,
            )
        )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("layout", type=Path)
    args, _ = parser.parse_known_args()
    rclpy.init()
    node = BoxPlacer(layout_lib.load(args.layout))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
