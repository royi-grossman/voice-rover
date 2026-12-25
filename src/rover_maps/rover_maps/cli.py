"""Save and load the robot's map, and compare two saved ones.

    ros2 run rover_maps maps save NAME
    ros2 run rover_maps maps load NAME [--near X Y YAW]
    ros2 run rover_maps maps compare OLD NEW

A map is a folder under out/maps: slam_toolbox's pose graph, the grid as map_server writes it, and
the named places. Loading first finds the robot on the saved map from one lidar scan (core.locate),
then hands that pose to slam_toolbox, which carries on mapping from there.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Pose2D
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import DeserializePoseGraph, SerializePoseGraph
from std_msgs.msg import Empty
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

from rover_interfaces.msg import PlaceArray
from rover_interfaces.srv import SavePlace
from rover_maps import core

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class Problem(Exception):
    """Said to the user in one line."""


def wait(node: Node, ready, what: str, timeout: float = 120.0):
    end = time.monotonic() + timeout
    while not (value := ready()):
        if time.monotonic() > end:
            raise Problem(f"no {what} after {timeout:.0f} s. Is the robot running?")
        rclpy.spin_once(node, timeout_sec=0.1)
    return value


def latest(node: Node, kind, topic: str, qos) -> list:
    box: list = []
    node.create_subscription(kind, topic, lambda m: box.__setitem__(slice(None), [m]), qos)
    return box


def call(node: Node, kind, name: str, request):
    client = node.create_client(kind, name)
    wait(node, client.service_is_ready, f"service {name}")
    future = client.call_async(request)
    wait(node, future.done, f"answer from {name}")
    return future.result()


def scan_points(scan: LaserScan, static: dict) -> np.ndarray:
    """The hits of one scan in the robot's frame (base_footprint)."""
    ranges = np.asarray(scan.ranges)
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    good = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < min(scan.range_max, 12.0))
    points = np.column_stack(
        [ranges[good] * np.cos(angles[good]), ranges[good] * np.sin(angles[good])]
    )
    frame = scan.header.frame_id
    while frame != "base_footprint":
        t = static[frame]
        q, p = t.transform.rotation, t.transform.translation
        yaw = 2.0 * math.atan2(q.z, q.w)
        turn = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        points = points @ turn.T + (p.x, p.y)
        frame = t.header.frame_id
    return points


def save(node: Node, folder: Path) -> None:
    grid = latest(node, OccupancyGrid, "map", LATCHED)
    places = latest(node, PlaceArray, "places", LATCHED)
    wait(node, lambda: grid, "map")
    wait(node, lambda: places, "list of places", 20.0)
    folder.mkdir(parents=True, exist_ok=True)
    request = SerializePoseGraph.Request(filename=str(folder / "graph"))
    if call(node, SerializePoseGraph, "slam_toolbox/serialize_map", request).result != 0:
        raise Problem("slam_toolbox could not write the pose graph")
    info = grid[0].info
    cells = np.array(grid[0].data, np.int8).reshape(info.height, info.width)
    origin = (info.origin.position.x, info.origin.position.y)
    core.save_grid(core.Grid(cells, round(info.resolution, 4), origin), folder)
    named = {
        p.name: [
            round(p.pose.position.x, 3),
            round(p.pose.position.y, 3),
            round(2.0 * math.atan2(p.pose.orientation.z, p.pose.orientation.w), 3),
        ]
        for p in places[0].places
        if p.name != "home"
    }
    (folder / "places.yaml").write_text(yaml.safe_dump(named))
    print(f"saved {folder}: {info.width} x {info.height} cells, {len(named)} places")


def load(node: Node, folder: Path, near: list[float] | None) -> None:
    started = time.monotonic()
    if not (folder / "graph.posegraph").is_file():
        raise Problem(f"there is no saved map in {folder}")
    static: dict = {}
    node.create_subscription(
        TFMessage,
        "/tf_static",
        lambda m: static.update({t.child_frame_id: t for t in m.transforms}),
        QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    scans = latest(node, LaserScan, "scan", qos_profile_sensor_data)
    live = latest(node, OccupancyGrid, "map", LATCHED)
    wait(node, lambda: live, "map from SLAM")  # it must be running before it can load
    wait(node, lambda: scans and scans[0].header.frame_id in static, "lidar scan")
    searched = time.monotonic()
    match = core.locate(core.load_grid(folder), scan_points(scans[0], static), near)
    print(
        f"searched the map in {time.monotonic() - searched:.1f} s: x {match.x:.2f} m, "
        f"y {match.y:.2f} m, heading {math.degrees(match.yaw):.0f} deg; "
        f"{match.score:.0%} of the rays agree, next best spot {match.runner_up:.0%}"
    )
    # A rough position has already settled which of two alike spots is meant.
    if not (match.sure if near is None else match.score >= core.MIN_SCORE):
        raise Problem(
            "I cannot tell for sure where I am on this map. "
            "Say roughly where the robot is: load NAME --near X Y YAW"
        )
    x, y, yaw = match.x, match.y, match.yaw
    reset = node.create_publisher(Empty, "places/reset", 1)
    wait(node, lambda: reset.get_subscription_count() > 0, "place registry")
    request = DeserializePoseGraph.Request(
        filename=str(folder / "graph"),
        match_type=DeserializePoseGraph.Request.START_AT_GIVEN_POSE,
        initial_pose=Pose2D(x=x, y=y, theta=yaw),
    )
    call(node, DeserializePoseGraph, "slam_toolbox/deserialize_map", request)
    buffer = Buffer()
    TransformListener(buffer, node)

    def there() -> bool:
        try:
            t = buffer.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform
        except TransformException:
            return False
        return math.hypot(t.translation.x - x, t.translation.y - y) < 0.3

    wait(node, there, "pose on the loaded map", 60.0)
    print(f"localised after {time.monotonic() - started:.1f} s")
    reset.publish(Empty())
    for name, (px, py, pyaw) in yaml.safe_load((folder / "places.yaml").read_text()).items():
        place = SavePlace.Request(name=name, use_current_pose=False)
        place.pose.position.x, place.pose.position.y = float(px), float(py)
        place.pose.orientation.z = math.sin(pyaw / 2)
        place.pose.orientation.w = math.cos(pyaw / 2)
        call(node, SavePlace, "places/save", place)
        print(f"place restored: {name}")


def compare(old: Path, new: Path) -> None:
    import cv2

    picture, added, gone = core.compare(core.load_grid(old), core.load_grid(new))
    target = new / f"compared_with_{old.name}.png"
    scale = max(1, 1000 // max(picture.shape[:2]))
    big = cv2.resize(picture, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    cv2.imwrite(str(target), big)
    print(f"{added} cells occupied only in {new.name}, {gone} only in {old.name}: {target}")


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(prog="maps", description="Save, load and compare maps.")
    parser.add_argument("--folder", type=Path, default=Path("out/maps"))
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("save").add_argument("name")
    loading = commands.add_parser("load")
    loading.add_argument("name")
    loading.add_argument(
        "--near", type=float, nargs=3, metavar=("X", "Y", "YAW"), help="within 1 m; radians"
    )
    comparing = commands.add_parser("compare")
    comparing.add_argument("old")
    comparing.add_argument("new")
    args = parser.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])
    folder = args.folder.resolve()
    node = None
    try:
        if args.command == "compare":
            compare(folder / args.old, folder / args.new)
            return
        rclpy.init()
        node = rclpy.create_node(
            "maps", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        if args.command == "save":
            save(node, folder / args.name)
        else:
            load(node, folder / args.name, args.near)
    except (Problem, FileNotFoundError, ValueError) as problem:
        sys.exit(f"maps: {problem}")
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
