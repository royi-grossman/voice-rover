"""The rule for narrow aisles holds from the first moment on, whatever the first maps look like."""

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")

from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from rover_fleet import traffic  # noqa: E402
from rover_interfaces.msg import Place, PlaceArray  # noqa: E402
from rover_maps.core import Grid, save_grid  # noqa: E402

RESOLUTION = 0.05


def hall() -> np.ndarray:
    """10 x 10 m, two racks, an aisle of 1.8 m between them (x = 5)."""
    cells = np.zeros((200, 200), np.int8)
    cells[[0, -1], :] = cells[:, [0, -1]] = 100
    for left in (72, 118):
        cells[40:160, left : left + 10] = 100
    return cells


def message(cells: np.ndarray) -> OccupancyGrid:
    grid = OccupancyGrid()
    grid.info.resolution = RESOLUTION
    grid.info.height, grid.info.width = cells.shape
    grid.data = cells.ravel().tolist()
    return grid


@pytest.fixture
def node(tmp_path):
    save_grid(Grid(hall(), RESOLUTION, (0.0, 0.0)), tmp_path)
    (tmp_path / "places.yaml").write_text("area A: [1.0, 1.0, 0.0]\n")
    rclpy.init(domain_id=33)
    node = traffic.TrafficNode(parameter_overrides=[Parameter("map", value=str(tmp_path))])
    node.told = []
    node.ready.publish = lambda msg: node.told.append(msg.data)
    yield node
    node.destroy_node()
    rclpy.shutdown()


def early_map() -> OccupancyGrid:
    """What a robot has drawn before it has loaded the saved map: a narrow strip around it."""
    cells = np.full((80, 80), -1, np.int8)
    cells[10:70, 20:56] = 0
    return message(cells)


def test_the_aisles_are_known_before_any_robot_has_a_map(node):
    assert node.aisles.count == 1
    assert node.aisles.at(5.0, 5.0) == 1


def test_an_early_map_does_not_replace_them(node):
    node.on_map("robot_1", early_map())
    assert node.aisles.at(5.0, 5.0) == 1
    assert not node.with_map


def test_ready_when_every_robot_has_the_map_and_its_places(node):
    places = PlaceArray(places=[Place(name="home"), Place(name="area A")])
    node.on_map("robot_1", early_map())
    node.on_places("robot_1", PlaceArray(places=[Place(name="home")]))
    node.on_places("robot_2", places)
    node.on_map("robot_1", message(hall()))
    node.on_map("robot_2", early_map())
    assert not node.told
    node.on_places("robot_1", places)
    assert not node.told
    node.on_map("robot_2", message(hall()))
    assert node.told == [True]


@pytest.fixture
def exploring():
    rclpy.init(domain_id=33)
    node = traffic.TrafficNode(parameter_overrides=[Parameter("explore", value=True)])
    node.told = []
    node.ready.publish = lambda msg: node.told.append(msg.data)
    node.clock = 100.0
    node.now = lambda: node.clock
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_the_aisles_of_a_map_that_is_still_growing(exploring):
    half = hall()
    half[100:] = -1
    # A lidar has looked through a gap: narrow, but between nothing.
    half[150:155, 20:60] = 0
    exploring.on_common_map(message(half))
    assert exploring.aisles.count == 1
    assert exploring.aisles.at(5.0, 3.5) == 1
    exploring.travellers["robot_2"].at = (5.0, 3.5)
    exploring.traffic.owners = {1: "robot_2"}
    exploring.clock += traffic.MAP_PERIOD
    exploring.on_common_map(message(hall()))
    assert exploring.aisles.at(5.0, 7.0) == exploring.aisles.at(5.0, 3.5) != 0
    assert exploring.traffic.owners == {exploring.aisles.at(5.0, 3.5): "robot_2"}


def test_ready_only_with_the_map_they_made_together(exploring, tmp_path):
    places = PlaceArray(places=[Place(name="area A")])
    for robot in exploring.robots:
        exploring.on_map(robot, message(hall()))
        exploring.on_places(robot, places)
    assert not exploring.told
    save_grid(Grid(hall(), RESOLUTION, (0.0, 0.0)), tmp_path)
    (tmp_path / "places.yaml").write_text("area A: [1.0, 1.0, 0.0]\n")
    exploring.on_saved_map(String(data=str(tmp_path)))
    assert not exploring.told
    for robot in exploring.robots:
        exploring.on_map(robot, message(hall()))
    assert exploring.told == [True]


def test_nobody_waits_for_a_robot_that_could_not_get_the_map(exploring, tmp_path):
    save_grid(Grid(hall(), RESOLUTION, (0.0, 0.0)), tmp_path)
    (tmp_path / "places.yaml").write_text("area A: [1.0, 1.0, 0.0]\n")
    exploring.on_saved_map(String(data=str(tmp_path)))
    exploring.on_map("robot_1", message(hall()))
    exploring.on_places("robot_1", PlaceArray(places=[Place(name="area A")]))
    assert not exploring.told
    exploring.on_without_map(String(data="robot_2"))
    assert exploring.told == [True]


def test_places_and_plans_are_judged_on_the_common_map(exploring):
    offset = PoseStamped()
    offset.pose.position.x, offset.pose.orientation.w = 0.3, 1.0
    exploring.on_offset("robot_2", offset)
    here = PoseStamped()
    here.pose.position.x = 2.0
    exploring.on_place("robot_2", here)
    assert exploring.travellers["robot_2"].at == pytest.approx((2.3, 0.0))
