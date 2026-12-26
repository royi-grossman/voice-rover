"""What the arm node decides, without a robot."""

from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest

from rover_arm import node, vision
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
