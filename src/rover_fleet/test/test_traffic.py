"""The rule for narrow aisles holds from the first moment on, whatever the first maps look like."""

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")

from nav_msgs.msg import OccupancyGrid  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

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
