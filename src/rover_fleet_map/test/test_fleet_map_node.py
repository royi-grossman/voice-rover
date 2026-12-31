"""The fleet_map executable between two robots whose maps lie 0.2 m apart."""

import math
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from rover_interfaces.msg import ExploreShare, Place, PlaceArray

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
OFF = 0.2  # m, where robot_2 believes to be too far to the left
RESOLUTION = 0.05


def room(known: slice, shift: float) -> OccupancyGrid:
    """10 x 6 m with a box in it, known between two columns."""
    cells = np.zeros((120, 200), np.int8)
    cells[[0, 1, -2, -1], :] = cells[:, [0, 1, -2, -1]] = 100
    cells[40:60, 90:100] = 100
    seen = np.full_like(cells, -1)
    seen[:, known] = cells[:, known]
    grid = OccupancyGrid()
    grid.info.resolution = RESOLUTION
    grid.info.height, grid.info.width = cells.shape
    grid.info.origin.position.x = -shift
    grid.data = seen.ravel().tolist()
    return grid


@pytest.fixture
def fleet(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "57")
    rclpy.init()
    node = rclpy.create_node("robots")
    binary = Path(get_package_prefix("rover_fleet_map")) / "lib/rover_fleet_map/fleet_map"
    process = subprocess.Popen([str(binary), "--ros-args", "-p", "period:=0.5"])
    yield node
    process.terminate()
    process.wait(10)
    node.destroy_node()
    rclpy.shutdown()


def wait_for(node, ready, seconds=20.0):
    end = time.monotonic() + seconds
    while not ready():
        assert time.monotonic() < end, "nothing came"
        rclpy.spin_once(node, timeout_sec=0.05)


def test_each_robot_gets_the_whole_on_its_own_map(fleet):
    got = {}
    keep = [
        fleet.create_subscription(
            kind, topic, lambda m, topic=topic: got.__setitem__(topic, m), LATCHED
        )
        for kind, topic in (
            (OccupancyGrid, "/robot_1/fleet/map"),
            (OccupancyGrid, "/robot_2/fleet/map"),
            (PoseStamped, "/robot_2/fleet/offset"),
        )
    ]
    keep.append(
        fleet.create_subscription(
            ExploreShare, "/robot_1/fleet/others", lambda m: got.__setitem__("others", m), 10
        )
    )
    places = PlaceArray()
    sign = Place(name="area A", source=Place.TAG, sign_distance=0.8)
    sign.pose.position.x, sign.pose.position.y = 5.0, 1.0
    sign.pose.orientation.z = sign.pose.orientation.w = math.sqrt(0.5)
    places.places = [sign]
    shares = fleet.create_publisher(ExploreShare, "/robot_2/explore/share", 10)
    maps = {
        name: fleet.create_publisher(OccupancyGrid, f"/{name}/map", LATCHED)
        for name in ("robot_1", "robot_2")
    }
    signs = {
        name: fleet.create_publisher(PlaceArray, f"/{name}/places", LATCHED)
        for name in ("robot_1", "robot_2")
    }
    signs["robot_1"].publish(places)
    sign.pose.position.x -= OFF
    signs["robot_2"].publish(places)

    def corrected():
        maps["robot_1"].publish(room(slice(0, 140), 0.0))
        maps["robot_2"].publish(room(slice(60, 200), OFF))
        offset = got.get("/robot_2/fleet/offset")
        return offset and abs(offset.pose.position.x - OFF) < 0.03

    wait_for(fleet, corrected)
    for name, shift in (("robot_1", 0.0), ("robot_2", OFF)):
        topic = f"/{name}/fleet/map"
        got.pop(topic, None)
        maps[name].publish(room(slice(0, 140) if name == "robot_1" else slice(60, 200), shift))
        wait_for(fleet, lambda topic=topic: topic in got)
        info = got[topic].info
        cells = np.array(got[topic].data).reshape(info.height, info.width)

        def at(x, y, info=info, cells=cells):
            column = int((x - info.origin.position.x) / RESOLUTION)
            return cells[int((y - info.origin.position.y) / RESOLUTION), column]

        assert at(1.0 - shift, 3.0) == 0 and at(9.0 - shift, 3.0) == 0
        assert np.count_nonzero(cells >= 0) == pytest.approx(200 * 120, rel=0.02)

    share = ExploreShare(robot="robot_2", exploring=True, position=Point(x=8.0, y=3.0))
    share.goal = [Point(x=9.0, y=3.0)]
    share.read = [Point(x=9.8, y=3.0, z=1.0)]

    def told():
        shares.publish(share)
        return "others" in got

    wait_for(fleet, told)
    others = got["others"]
    assert others.robot == "robot_2" and others.exploring
    assert others.goal[0].x == pytest.approx(9.0 + OFF, abs=0.04)
    assert (others.read[0].x, others.read[0].z) == pytest.approx((9.8 + OFF, 1.0), abs=0.04)

    # All have loaded one saved map.
    fleet.create_publisher(String, "/fleet/saved_map", LATCHED).publish(String(data="x"))
    got.pop("/robot_2/fleet/offset")
    signs["robot_2"].publish(PlaceArray())
    maps["robot_2"].publish(room(slice(0, 200), 0.0))
    wait_for(fleet, lambda: "/robot_2/fleet/offset" in got)
    assert abs(got["/robot_2/fleet/offset"].pose.position.x) < 0.05
