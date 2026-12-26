"""What the arm node decides, without a robot."""

import threading
from collections import defaultdict
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from sensor_msgs.msg import Image

from rover_arm import boxes, node, vision
from rover_arm.approach import Pose
from rover_interfaces.action import HandleBox


def robot_that_sees(z: float) -> MagicMock:
    """Stands for the node: the red box is seen with its underside at this height."""
    robot = MagicMock()
    robot._items, robot._holding = {20: "red box"}, ""
    robot._item_size, robot._place_ahead = [0.09, 0.09, 0.12], 0.58
    robot._has_fallen.return_value = False
    robot._robot.return_value = Pose(0.0, 0.0, 0.0)
    robot._look.return_value = vision.Upright(0.8, 0.0, z, 0.0)
    robot._view = SimpleNamespace(target=None)
    return robot


def test_a_lost_box_that_is_back_on_the_table_is_fetched_from_there():
    robot = robot_that_sees(0.425)
    with pytest.raises(node.Failed) as failure:
        node.ArmNode._pick(robot, "red box", None, here=True)
    assert failure.value.advice == HandleBox.Result.LOOK_ELSEWHERE
    robot._grasp.assert_not_called()


def test_a_lost_box_on_the_floor_is_picked_up_from_there():
    robot = robot_that_sees(0.002)
    node.ArmNode._pick(robot, "red box", None, here=True)
    robot._grasp.assert_called_once()


def picture(monkeypatch, found: list, since=0) -> SimpleNamespace:
    """The node gets one picture in which `found` is recognised, one list for each box."""
    monkeypatch.setattr(node.boxes, "find", lambda *_: found)
    robot = SimpleNamespace(
        _looking_since=Time(nanoseconds=since), _camera=np.eye(3), _searching=threading.Lock(),
        _cloud=np.empty((0, 3)), _tf=MagicMock(), _surfaces=[0.0, 0.425],
        _parcel=boxes.Parcel(0.09, 0.12, (0.078, 0.104)),
        _hues={20: 2.0, 21: 226.0}, _seen=defaultdict(list), _fallen=defaultdict(int),
        _unplaced=defaultdict(int),
    )  # fmt: skip
    robot._tf.lookup_transform.return_value = TransformStamped()
    image = Image(height=1, width=1, step=3, encoding="rgb8", data=bytes(3))
    image.header.stamp.sec = 1
    node.ArmNode._on_image(robot, image)
    assert not robot._searching.locked()
    return robot


def candidate(x: float, lying=False) -> boxes.Found:
    return boxes.Found(vision.Upright(x, 0.0, 0.0, 0.0), lying, 0.1, 1.0)


def test_a_box_goes_by_its_colour_and_the_best_fit_counts(monkeypatch):
    robot = picture(monkeypatch, [[candidate(1.0), candidate(2.0)], []])
    assert [box.x for box in robot._seen[20]] == [1.0]
    assert not robot._seen[21] and not robot._fallen


def test_a_box_on_its_side_counts_as_fallen_and_is_not_gripped(monkeypatch):
    robot = picture(monkeypatch, [[], [candidate(1.0, lying=True)]])
    assert robot._fallen == {21: 1} and not robot._seen[21]


def test_a_picture_from_before_the_look_is_ignored(monkeypatch):
    assert not picture(monkeypatch, [[candidate(1.0)], []], since=2 * 10**9)._seen
