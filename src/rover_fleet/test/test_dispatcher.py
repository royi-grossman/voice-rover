import pytest

rclpy = pytest.importorskip("rclpy")

from std_msgs.msg import Bool, String  # noqa: E402

from rover_fleet.dispatcher import Dispatcher  # noqa: E402
from rover_interfaces.msg import MissionStatus, VoiceCommand  # noqa: E402


@pytest.fixture
def dispatcher():
    rclpy.init(domain_id=31)
    node = Dispatcher()
    node.given, node.spoken = [], []
    node.ready = True
    node.order = lambda robot, command: node.given.append((robot, command.action, command.place))
    node.say.publish = lambda msg: node.spoken.append(msg.data)
    node.now = lambda: 100.0
    for robot in node.robots:
        node.states[robot] = MissionStatus.NAVIGATING
    yield node
    node.destroy_node()
    rclpy.shutdown()


def tell(node, text):
    node.on_text(False, String(data=text))


@pytest.mark.parametrize("stop", ["robot one, stop", "both robots stop", "stop"])
def test_after_a_stop_no_robot_gets_an_order_that_was_waiting(dispatcher, stop):
    tell(dispatcher, "send a robot to area C")
    assert len(dispatcher.jobs) == 1
    tell(dispatcher, stop)
    dispatcher.given.clear()
    for robot in dispatcher.robots:  # the stopped one is free now
        dispatcher.states[robot] = MissionStatus.IDLE
    dispatcher.next_job()
    assert dispatcher.given == []
    assert "dropped" in dispatcher.spoken[-1]


def test_a_stop_from_the_stop_listener_drops_them_too(dispatcher):
    tell(dispatcher, "send a robot to area C")
    dispatcher.on_everybody(VoiceCommand(action=VoiceCommand.STOP))
    assert not dispatcher.jobs


def test_a_waiting_order_goes_to_the_first_robot_that_is_free(dispatcher):
    tell(dispatcher, "send a robot to area C")
    dispatcher.states["robot_2"] = MissionStatus.SUCCEEDED
    dispatcher.next_job()
    assert dispatcher.given == [("robot_2", VoiceCommand.GO_TO, "area C")]


def test_an_order_with_a_name_goes_to_that_robot_at_once(dispatcher):
    tell(dispatcher, "robot two, go to area B")
    assert dispatcher.given == [("robot_2", VoiceCommand.GO_TO, "area B")]


def test_nobody_drives_before_every_robot_is_on_the_map(dispatcher):
    dispatcher.ready = False
    tell(dispatcher, "robot two, go to area B")
    assert dispatcher.given == []
    assert "finding themselves" in dispatcher.spoken[-1]
    dispatcher.on_ready(Bool(data=True))
    assert dispatcher.given == [("robot_2", VoiceCommand.GO_TO, "area B")]


@pytest.mark.parametrize("stop", ["robot one, stop", "stop"])
def test_a_stop_drops_the_orders_given_too_early(dispatcher, stop):
    dispatcher.ready = False
    tell(dispatcher, "robot two, go to area B")
    tell(dispatcher, stop)
    dispatcher.given.clear()
    dispatcher.on_ready(Bool(data=True))
    assert dispatcher.given == []
