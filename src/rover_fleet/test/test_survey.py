import math

import pytest

pytest.importorskip("rclpy")

from rover_fleet.frames import Shift  # noqa: E402
from rover_fleet.survey import SILENT, Progress, plan  # noqa: E402
from rover_interfaces.msg import MissionStatus  # noqa: E402

EXPLORING = MissionStatus(state=MissionStatus.EXPLORING, detail="exploring")
EXPLORED = MissionStatus(state=MissionStatus.SUCCEEDED, detail="explored")
STOPPED = MissionStatus(state=MissionStatus.IDLE, detail="stopped")
PAUSED = MissionStatus(state=MissionStatus.PAUSED)


@pytest.fixture
def progress():
    p = Progress(["robot_1", "robot_2"])
    for robot in p.exploring:
        p.status(robot, 1.0, STOPPED)
    return p


def test_the_survey_ends_with_the_last_robot(progress):
    assert not progress.done(1.0)
    progress.status("robot_1", 2.0, EXPLORING)
    progress.status("robot_2", 2.0, EXPLORING)
    progress.status("robot_1", 3.0, EXPLORED)
    assert not progress.done(3.0)
    progress.status("robot_2", 4.0, EXPLORED)
    assert progress.done(4.0)


def test_a_stop_ends_no_survey_and_a_pause_keeps_it_open(progress):
    progress.status("robot_1", 2.0, EXPLORING)
    progress.status("robot_2", 2.0, EXPLORING)
    progress.status("robot_1", 3.0, STOPPED)
    progress.status("robot_2", 3.0, PAUSED)
    assert not progress.done(3.0)
    progress.status("robot_1", 4.0, EXPLORING)
    progress.status("robot_1", 5.0, EXPLORED)
    progress.status("robot_2", 5.0, PAUSED)
    assert not progress.done(5.0)


def test_another_success_is_no_exploration(progress):
    progress.status("robot_1", 2.0, MissionStatus(state=MissionStatus.SUCCEEDED, detail="arrived"))
    assert not progress.done(2.0)


def test_a_robot_that_died_exploring_holds_up_nobody(progress):
    progress.status("robot_1", 2.0, EXPLORING)
    progress.status("robot_2", 2.0, EXPLORING)
    progress.status("robot_1", 3.0, EXPLORED)
    assert not progress.done(3.0)
    assert progress.done(2.5 + SILENT)


def test_shifts_undo_each_other():
    shift = Shift(1.0, -2.0, 0.4)
    x, y, yaw = shift.inverse().apply(*shift.apply(3.0, 4.0, 0.1))
    assert (x, y, yaw) == pytest.approx((3.0, 4.0, 0.1))
    assert Shift(1.0, 0.0, math.pi / 2).apply(1.0, 0.0)[:2] == pytest.approx((1.0, 1.0))


def test_the_plan_names_every_graph_with_its_shift(tmp_path):
    shifts = {"robot_1": Shift(), "robot_2": Shift(0.1, 0.2, 0.01)}
    result = plan(tmp_path, ["robot_1", "robot_2"], shifts, {"robot_2": {"area A": [1, 2, 0, 9]}})
    assert result["robots"][1]["shift"] == [0.1, 0.2, 0.01]
    assert result["robots"][1]["places"] == {"area A": [1, 2, 0, 9]}
    assert result["robots"][0]["places"] == {}
