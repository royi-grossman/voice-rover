import math

import pytest

rclpy = pytest.importorskip("rclpy")

from rover_fleet import survey  # noqa: E402
from rover_fleet.frames import Shift  # noqa: E402
from rover_fleet.survey import SILENT, Problem, Progress, plan  # noqa: E402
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


@pytest.fixture
def node(monkeypatch):
    rclpy.init(domain_id=34)
    node = survey.Survey()
    node.clock, node.spoken, node.published, node.loaded = 100.0, [], [], []
    node.now = lambda: node.clock
    node.say.publish = lambda msg: node.spoken.append(msg.data)
    node.saved.publish = lambda msg: node.published.append(msg.data)
    node.without_map.publish = lambda msg: node.published.append(msg.data)
    node.join = lambda: []
    monkeypatch.setattr(survey, "get_package_prefix", lambda package: "/there")
    node.run = lambda command: node.loaded.append(command[command.index("-r") + 1])
    for robot in node.robots:
        node.stands[robot], node.stood[robot] = (0.0, 0.0, 0.0), node.clock
    yield node
    node.destroy_node()
    rclpy.shutdown()


def explore(node):
    for robot in node.robots:
        node.on_status(robot, EXPLORING)
        node.on_status(robot, EXPLORED)
    node.look()
    if node.work:
        node.work.join(10.0)


def test_every_robot_gets_the_map_once(node):
    explore(node)
    assert node.loaded == ["__ns:=/robot_1", "__ns:=/robot_2"]
    assert node.published == ["", str(node.folder)]
    explore(node)
    assert len(node.published) == 2, "they are on that map already"


@pytest.mark.parametrize("trouble", ["silent", "fails"])
def test_one_robot_that_is_gone_does_not_keep_the_map_from_the_other(node, trouble):
    if trouble == "silent":
        node.stood["robot_2"] -= SILENT + 1.0
    else:

        def run(command):
            if "__ns:=/robot_2" in command:
                raise Problem("maps failed (1)")
            node.loaded.append("robot_1")

        node.run = run
    explore(node)
    assert len(node.loaded) == 1
    assert node.published == ["robot_2", str(node.folder)]
    assert "Robot two is missing" in node.spoken[-1]


def test_a_robot_without_a_pose_graph_is_named(node):
    node.join = lambda: ["robot_1"]
    explore(node)
    assert "only robot one has seen" in node.spoken[-1]


def test_after_a_failure_the_next_exploration_is_tried_again(node):
    def fail():
        raise Problem("no robot could save its map")

    node.join, join = fail, node.join
    explore(node)
    assert not node.published and "explore again" in node.spoken[-1]
    node.look()
    assert len(node.spoken) == 2, "not again by itself"
    node.join = join
    explore(node)
    assert node.published == ["", str(node.folder)]
