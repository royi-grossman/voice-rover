"""Watches lidar against map; after a surprise move, stops the robot and finds it again.

/scan and /map go in. /localisation/lost (std_msgs/Bool, latched) says when the robot does not
know where it is: the mission stops and refuses to drive. When exactly one spot of the map fits,
SLAM is put there. Otherwise the robot asks to be shown: publish a rough pose on /initialpose
(RViz: "2D Pose Estimate").
"""

from __future__ import annotations

import math
import tempfile
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Pose2D, PoseWithCovarianceStamped
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import DeserializePoseGraph, Pause, SerializePoseGraph
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

from rover_interfaces.msg import PlaceArray
from rover_maps import core as maps
from rover_maps.cli import scan_points
from rover_relocalise import core

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Saving SLAM's pose graph takes long and grows with it (22 MB after 8 minutes), so it is
# done rarely and only after driving. The map to search in is cheap to keep and kept often.
SNAPSHOT_EVERY = 45.0  # s
SNAPSHOT_AFTER = 1.5  # m driven since the last one


class WatchNode(Node):
    def __init__(self):
        super().__init__("localisation_watch")
        below = self.declare_parameter("fit_below", 0.5).value
        seconds = self.declare_parameter("for_seconds", 1.5).value
        self.alarm = core.Alarm(below, seconds)
        self.folder = Path(tempfile.mkdtemp(prefix="rover_relocalise_"))
        self.snapshots = core.History(age=4.0)  # graph files of SLAM while all was well
        self.grids = core.History(age=4.0, keep=8)  # and its map
        self.grid_kept_at = -math.inf
        self.saved_where = None
        self.number = 0
        self.saved_at = -math.inf
        self.saving = False
        self.scan: LaserScan | None = None
        self.grid: maps.Grid | None = None
        self.places: list = []
        self.static: dict = {}
        self.lost = False
        self.searching = False
        self.graph: tuple | None = None  # (graph file, map) to go back to while lost

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(
            TFMessage,
            "/tf_static",
            lambda m: self.static.update({t.child_frame_id: t for t in m.transforms}),
            QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(
            LaserScan, "scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data
        )
        self.create_subscription(OccupancyGrid, "map", self.on_map, LATCHED)
        self.create_subscription(PlaceArray, "places", self.on_places, LATCHED)
        self.create_subscription(PoseWithCovarianceStamped, "initialpose", self.on_shown, 1)
        self.flag = self.create_publisher(Bool, "localisation/lost", LATCHED)
        self.voice = self.create_publisher(String, "voice/say", 10)
        self.serialize = self.create_client(SerializePoseGraph, "slam_toolbox/serialize_map")
        self.deserialize = self.create_client(DeserializePoseGraph, "slam_toolbox/deserialize_map")
        self.pause = self.create_client(Pause, "slam_toolbox/pause_new_measurements")
        self.clear = [
            self.create_client(ClearEntireCostmap, f"{n}/clear_entirely_{n}")
            for n in ("global_costmap", "local_costmap")
        ]
        self.flag.publish(Bool(data=False))
        self.create_timer(0.2, self.watch)

    def on_map(self, msg: OccupancyGrid):
        cells = np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width)
        origin = (msg.info.origin.position.x, msg.info.origin.position.y)
        self.grid = maps.Grid(cells, msg.info.resolution, origin)

    def on_places(self, msg: PlaceArray):
        self.places = [(p.name, p.pose.position.x, p.pose.position.y) for p in msg.places]

    def say(self, text: str):
        self.get_logger().info(f"say: {text}")
        self.voice.publish(String(data=text))

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def pose(self, at: Time | None = None) -> tuple[float, float, float] | None:
        try:
            t = self.buffer.lookup_transform("map", "base_footprint", at or Time()).transform
        except TransformException:
            return None
        return t.translation.x, t.translation.y, 2.0 * math.atan2(t.rotation.z, t.rotation.w)

    def points(self) -> np.ndarray | None:
        if self.scan is None or self.scan.header.frame_id not in self.static:
            return None
        return scan_points(self.scan, self.static)

    def fit(self):
        # The pose of the moment the scan was taken: turning, a tenth of a second is many degrees.
        points = self.points()
        if points is None:
            return None
        pose = self.pose(Time.from_msg(self.scan.header.stamp))
        if pose is None or self.grid is None:
            return None
        return core.agreement(self.grid, points, pose)

    def watch(self):
        if self.lost:
            return
        fit = self.fit()
        if fit is None:
            return
        now = self.now()
        self.get_logger().debug(f"fit {fit[0]:.2f} of {fit[1]}")
        if self.alarm.update(*fit, now):
            self.get_logger().warning(f"only {fit[0]:.0%} of {fit[1]} rays fit the map")
            self.lose(now)
        elif fit[0] >= 0.7:
            if now - self.grid_kept_at >= 2.0:
                self.grids.add(now, self.grid)
                self.grid_kept_at = now
            if self.worth_saving(now):
                self.snapshot(now)

    def worth_saving(self, now: float) -> bool:
        if self.saved_where is None:
            return True
        x, y, _ = self.pose()
        driven = math.hypot(x - self.saved_where[0], y - self.saved_where[1])
        return now - self.saved_at >= SNAPSHOT_EVERY and driven >= SNAPSHOT_AFTER

    def snapshot(self, now: float):
        """Keeps SLAM's state while it is good, so that there is something to go back to."""
        if self.saving or not self.serialize.service_is_ready():
            return
        self.saving, self.saved_at, self.saved_where = True, now, self.pose()
        self.number = (self.number + 1) % 3
        path = str(self.folder / f"graph{self.number}")

        def done(future):
            self.saving = False
            if future.result() is not None and future.result().result == 0:
                self.snapshots.add(now, path)

        self.serialize.call_async(SerializePoseGraph.Request(filename=path)).add_done_callback(done)

    def lose(self, now: float):
        self.lost = True
        self.flag.publish(Bool(data=True))
        path, grid = self.snapshots.before(now), self.grids.before(now)
        self.graph = (path, grid) if path and grid else None
        if self.pause.service_is_ready():
            self.pause.call_async(Pause.Request())  # no wrong scans into the map
        self.say("What I see doesn't fit my map. I think I have been moved, so I'm stopping.")
        self.start_search(None)

    def on_shown(self, msg: PoseWithCovarianceStamped):
        if not self.lost or self.searching:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.start_search((p.x, p.y, 2.0 * math.atan2(q.z, q.w)))

    def start_search(self, near):
        self.searching = True
        threading.Thread(target=self.search, args=(near,), daemon=True).start()

    def search(self, near):
        try:
            self.find(near)
        finally:
            self.searching = False

    def find(self, near):
        if self.graph is None:
            self.say("I have no good map to look for myself on yet.")
            return
        graph, grid = self.graph
        time.sleep(2.0)  # until the robot stands
        first = maps.locate(grid, self.points(), near)
        time.sleep(1.0)
        second = maps.locate(grid, self.points(), near)
        self.get_logger().info(f"search: {first} then {second}")
        if near is None:
            found = core.convincing(first, second)
        else:  # the rough position has settled which of two alike spots is meant
            found = second.score >= maps.MIN_SCORE
        if not found:
            self.say("I can't tell for sure where I am. Please show me on the map.")
            return
        if not self.put_slam(graph, second):
            self.say("I know where I am, but I could not put my map back there.")
            return
        self.say(f"I found myself again, {core.whereabouts(second.x, second.y, self.places)}.")
        self.alarm.reset()
        self.snapshots.clear()
        self.grids.clear()
        self.saved_at, self.saved_where = -math.inf, None
        self.lost = False
        self.flag.publish(Bool(data=False))

    def call(self, client, request, timeout: float = 20.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(0.05)
        return future.result() if future.done() else None

    def put_slam(self, graph: str, match: maps.Match) -> bool:
        request = DeserializePoseGraph.Request(
            filename=graph,
            match_type=DeserializePoseGraph.Request.START_AT_GIVEN_POSE,
            initial_pose=Pose2D(x=match.x, y=match.y, theta=match.yaw),
        )
        if self.call(self.deserialize, request) is None:
            return False
        self.call(self.pause, Pause.Request())  # it was paused: this resumes
        end = time.monotonic() + 30.0
        while time.monotonic() < end:
            pose = self.pose()
            if pose and math.hypot(pose[0] - match.x, pose[1] - match.y) < 0.4:
                for client in self.clear:
                    self.call(client, ClearEntireCostmap.Request(), 5.0)
                return True
            time.sleep(0.2)
        return False


def main(args=None):
    rclpy.init(args=args)
    node = WatchNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
