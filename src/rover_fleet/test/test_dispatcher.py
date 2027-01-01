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


@pytest.mark.parametrize(
    "text, told",
    [
        ("robot two, go to area B", ["robot_1"]),
        ("robot one, go to area B", ["robot_2"]),
        ("send a robot to area C", ["robot_1", "robot_2"]),
        ("yes", ["robot_2"]),  # the first robot gets the answer itself
        ("both robots stop", []),  # they hear it themselves
    ],
)
def test_an_order_for_another_robot_drops_an_open_question(dispatcher, text, told):
    heard = []
    for robot in dispatcher.robots:
        dispatcher.others[robot].publish = lambda _, robot=robot: heard.append(robot)
    tell(dispatcher, text)
    assert heard == told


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


def test_a_garbled_order_and_a_yes_do_not_get_round_that(dispatcher):
    dispatcher.ready = False
    for text in ("pilted area B", "robot two, pilted area B", "yes"):
        tell(dispatcher, text)
        assert "Say it again" in dispatcher.spoken[-1]
    dispatcher.on_ready(Bool(data=True))
    assert dispatcher.given == []


def test_a_bare_place_after_a_question_goes_to_the_robot_that_asked(dispatcher):
    """It may be a "no" heard as "north corner"; that robot asks again instead of driving."""
    dispatcher.states["robot_1"] = MissionStatus.IDLE
    question = String(data="Did you mean I should go to area B?")
    dispatcher.on_robot_says("robot_2", question)
    tell(dispatcher, "area C")
    assert dispatcher.given == [("robot_2", VoiceCommand.GO_TO, "area C")]
    dispatcher.on_robot_says("robot_2", question)
    tell(dispatcher, "what a day")  # settles the question
    dispatcher.given.clear()
    tell(dispatcher, "area C")
    assert dispatcher.given == [("robot_1", VoiceCommand.GO_TO, "area C")]


def test_exploring_is_for_all_robots_unless_one_is_named(dispatcher):
    tell(dispatcher, "explore the building")
    assert dispatcher.given == [(robot, VoiceCommand.EXPLORE, "") for robot in dispatcher.robots]
    dispatcher.given.clear()
    tell(dispatcher, "robot two, explore")
    assert dispatcher.given == [("robot_2", VoiceCommand.EXPLORE, "")]


def test_in_an_unknown_building_the_robots_explore_first(dispatcher):
    dispatcher.ready, dispatcher.explore = False, True
    for robot in dispatcher.robots:
        dispatcher.states[robot] = MissionStatus.IDLE
    tell(dispatcher, "send a robot to area B")
    assert not dispatcher.early and "explore it first" in dispatcher.spoken[-1]
    tell(dispatcher, "explore the building")
    assert len(dispatcher.given) == len(dispatcher.robots)
    dispatcher.given.clear()
    dispatcher.states["robot_1"] = MissionStatus.EXPLORING
    tell(dispatcher, "robot two, go to area B")
    assert not dispatcher.given and dispatcher.early
    dispatcher.on_ready(Bool(data=True))
    assert dispatcher.given == [("robot_2", VoiceCommand.GO_TO, "area B")]


def test_a_robot_without_the_map_is_not_sent_to_places(dispatcher):
    dispatcher.without_map = {"robot_1"}
    for robot in dispatcher.robots:
        dispatcher.states[robot] = MissionStatus.IDLE
    tell(dispatcher, "send a robot to area C")
    assert dispatcher.given == [("robot_2", VoiceCommand.GO_TO, "area C")]


@pytest.mark.parametrize("ready", [True, False])
@pytest.mark.parametrize("text", ["robot three, go home", "send robot four to area C"])
def test_an_order_for_a_robot_that_is_not_there_is_refused(dispatcher, text, ready):
    dispatcher.ready = ready
    tell(dispatcher, text)
    assert dispatcher.given == [] and not dispatcher.jobs and not dispatcher.early
    assert len(dispatcher.spoken) == 1 and dispatcher.spoken[0].startswith("There is no robot ")


def test_a_stop_for_a_robot_that_is_not_there_stops_all(dispatcher):
    stops = []
    dispatcher.everybody.publish = lambda command: stops.append(command.action)
    tell(dispatcher, "robot three, stop")
    assert stops == [VoiceCommand.STOP]
