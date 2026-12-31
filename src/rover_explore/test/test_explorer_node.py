"""The explorer executable against a fake map, robot and Nav2."""

import itertools
import math
import subprocess
import time
from pathlib import Path
from types import SimpleNamespace

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, TransformStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster

from rover_interfaces.action import Explore
from rover_interfaces.msg import ExploreShare, Place, PlaceArray


def executable(package, name):
    """The binary itself: killing `ros2 run` would leave it running."""
    return str(Path(get_package_prefix(package)) / "lib" / package / name)


LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def room(explored_width):
    """A 6 x 4 m walled room, known up to `explored_width` metres."""
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution, grid.info.width, grid.info.height = 0.1, 60, 40
    known = int(explored_width * 10)
    grid.data = [
        -1 if x >= known else 100 if x in (0, 59) or y in (0, 39) else 0
        for y in range(40)
        for x in range(60)
    ]
    return grid


class World(Node):
    """Publishes TF and the map; its Nav2 teleports the robot and reveals the room."""

    def __init__(self):
        super().__init__("world")
        group = ReentrantCallbackGroup()
        self.pose = (1.0, 2.0, 0.0)
        self.arrive = True
        self.fail = False  # Nav2 gives up on every goal
        self.lost_at = None  # when SLAM stopped to update the pose
        self.silent = 0  # so many goals are accepted and never begun, as Nav2 can do it
        self.closing = False
        self.goals, self.cancelled = [], 0
        self.driving, self.overlaps = 0, 0
        self.map = self.create_publisher(OccupancyGrid, "map", LATCHED)
        self.costmap = self.create_publisher(OccupancyGrid, "global_costmap/costmap", LATCHED)
        self.places = self.create_publisher(PlaceArray, "places", LATCHED)
        self.tf = TransformBroadcaster(self)
        self.create_timer(0.05, self._publish_tf, callback_group=group)
        ActionServer(
            self, NavigateToPose, "navigate_to_pose", self._drive,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group,
        )  # fmt: skip
        self.explore = ActionClient(self, Explore, "explore", callback_group=group)
        self.map.publish(room(4.0))

    def _publish_tf(self):
        x, y, yaw = self.pose
        now = self.lost_at or self.get_clock().now().to_msg()
        base = TransformStamped()
        base.header.stamp, base.header.frame_id = now, "map"
        base.child_frame_id = "base_footprint"
        base.transform.translation.x, base.transform.translation.y = x, y
        base.transform.rotation.z = math.sin(yaw / 2)
        base.transform.rotation.w = math.cos(yaw / 2)
        camera = TransformStamped()
        camera.header.stamp, camera.header.frame_id = now, "base_footprint"
        camera.child_frame_id = "camera_link"
        camera.transform.rotation.w = 1.0
        self.tf.sendTransform([base, camera])

    def _drive(self, handle):
        self.overlaps += self.driving > 0
        self.driving += 1
        try:
            return self._follow(handle)
        finally:
            self.driving -= 1

    def _follow(self, handle):
        target = handle.request.pose.pose
        yaw = 2 * math.atan2(target.orientation.z, target.orientation.w)
        self.goals.append((target.position.x, target.position.y, yaw))
        number = len(self.goals)
        if self.silent:
            self.silent -= 1
            while len(self.goals) == number and not self.closing:  # not even cancelled before
                time.sleep(0.05)
            handle.canceled() if handle.is_cancel_requested else handle.abort()
            return NavigateToPose.Result()
        handle.publish_feedback(NavigateToPose.Feedback())
        if self.fail:
            time.sleep(0.1)
            handle.abort()
            return NavigateToPose.Result()
        deadline = time.monotonic() + (0.3 if self.arrive else 60.0)
        while time.monotonic() < deadline and not self.closing:
            if handle.is_cancel_requested:
                time.sleep(0.6)  # Nav2 takes a while to wind a goal down
                self.cancelled += 1
                handle.canceled()
                return NavigateToPose.Result()
            if len(self.goals) > number:  # as in Nav2, a newer goal takes over
                handle.abort()
                return NavigateToPose.Result()
            time.sleep(0.05)
        if self.closing:
            handle.abort()
            return NavigateToPose.Result()
        self.pose = self.goals[-1]
        self.map.publish(room(6.0))
        handle.succeed()
        return NavigateToPose.Result()


@pytest.fixture
def world(request):
    options = {"rate": 5.0, "use_sim_time": "false", "look_round": "false"}
    options.update(getattr(request, "param", {}))
    process = subprocess.Popen(
        [executable("rover_explore", "explorer"), "--ros-args",
         *itertools.chain(*(("-p", f"{name}:={value}") for name, value in options.items()))]
    )  # fmt: skip
    rclpy.init()
    node = World()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    def until(condition, timeout=40.0):
        deadline = time.monotonic() + timeout
        while not condition():
            assert time.monotonic() < deadline, f"goals={node.goals}"
            executor.spin_once(timeout_sec=0.05)

    node.until = until
    until(node.explore.server_is_ready)
    yield node
    node.closing = True  # release the fake Nav2 threads
    executor.shutdown(timeout_sec=5.0)
    node.destroy_node()
    rclpy.shutdown()
    process.terminate()
    process.wait(timeout=10)


def start(world, until_place=""):
    future = world.explore.send_goal_async(Explore.Goal(until_place=until_place))
    world.until(future.done)
    return future.result(), future.result().get_result_async()


def test_explores_the_frontier_then_inspects_and_finishes(world):
    _, result = start(world)
    world.until(result.done)
    assert result.result().status == GoalStatus.STATUS_SUCCEEDED
    assert result.result().result.complete
    assert result.result().result.explored_area == pytest.approx(58 * 38 * 0.01, abs=0.1)
    assert world.goals[0][0] == pytest.approx(3.95, abs=0.2), "first goal is the frontier"
    assert len(world.goals) > 1, "camera coverage adds viewpoints"


# Way for a metre of wall so small that no wall is worth it.
@pytest.mark.parametrize("world", [{"way_per_metre": 0.01}], indirect=True)
@pytest.mark.parametrize("place", ["", "area B"])
def test_drives_for_every_leftover_only_if_a_place_is_looked_for(world, place):
    _, result = start(world, place)
    world.until(result.done)
    assert result.result().result.complete
    spots = {(round(x, 1), round(y, 1)) for x, y, _ in world.goals}
    assert len(spots) == 1 if not place else len(spots) > 1, spots


def test_stops_as_soon_as_the_wanted_place_is_known(world):
    world.arrive = False
    _, result = start(world, "area B")
    world.until(lambda: world.goals)
    world.places.publish(PlaceArray(places=[Place(name="area B")]))
    world.until(result.done)
    assert result.result().status == GoalStatus.STATUS_SUCCEEDED
    assert not result.result().result.complete
    world.until(lambda: world.cancelled == 1)


def test_drives_on_without_stopping_when_the_goal_was_seen_from_afar(world):
    world.arrive = False
    start(world)
    world.until(lambda: world.goals)
    world.map.publish(room(6.0))
    world.until(lambda: len(world.goals) == 2)
    assert world.cancelled == 0, "the robot was stopped between two goals"
    assert world.overlaps == 1


@pytest.mark.parametrize(
    "world",
    [{"read_on_the_way": "true", "max_value": 4.0, "leave": 0.0, "region": 50.0}],
    indirect=True,
)
def test_changes_to_a_better_goal_on_the_way(world):
    world.arrive = False
    world.map.publish(room(6.0))  # nothing unknown: only walls to read
    handle, _ = start(world)
    world.until(lambda: world.goals)
    first = world.goals[0]
    # Carried off to the other end of the room, close to walls that nobody has read.
    world.pose = (5.0 if first[0] < 3.0 else 1.0, 2.0, 0.0 if first[0] < 3.0 else math.pi)
    world.until(lambda: len(world.goals) > 1)
    assert world.cancelled == 0
    handle.cancel_goal_async()


def test_a_goal_that_nav2_lost_is_not_blamed(world):
    """Chosen again after 5 s. Before that it was given up after 20 s, and never tried again."""
    world.arrive = False
    world.silent = 1
    handle, result = start(world)
    began = time.monotonic()
    world.until(lambda: len(world.goals) == 2)
    assert 4.0 < time.monotonic() - began < 12.0
    assert world.goals[1] == pytest.approx(world.goals[0], abs=0.05), "the target was blacklisted"
    # And it still waits for the end of a goal that it cancels.
    handle.cancel_goal_async()
    world.until(result.done)
    assert world.cancelled == 1


def test_cancel_stops_driving(world):
    world.arrive = False
    handle, result = start(world)
    world.until(lambda: world.goals)
    handle.cancel_goal_async()
    world.until(result.done)
    assert result.result().status == GoalStatus.STATUS_CANCELED
    world.until(lambda: world.cancelled == 1)


# Slow decisions, so that a goal sent at once differs from one sent at the next tick.
@pytest.mark.parametrize("world", [{"rate": 0.2}], indirect=True)
def test_a_goal_cancelled_from_outside_is_not_given_up(world):
    world.arrive = False
    _, result = start(world)
    world.until(lambda: world.goals)
    cancel = world.create_client(CancelGoal, "navigate_to_pose/_action/cancel_goal")
    world.until(cancel.service_is_ready)
    cancel.call_async(CancelGoal.Request())  # all goals, as the mission's STOP does
    world.until(lambda: world.cancelled == 1)
    watch = time.monotonic() + 2.0
    world.until(lambda: time.monotonic() > watch)
    assert len(world.goals) == 1, "a new goal was sent at once"
    world.until(lambda: len(world.goals) == 2)
    assert world.goals[1] == pytest.approx(world.goals[0], abs=0.05), "the target was blacklisted"
    assert not result.done()


# The test holds the clock, so that it decides when the next tick is due.
@pytest.mark.parametrize("world", [{"rate": 1.0, "use_sim_time": "true"}], indirect=True)
def test_a_tick_due_right_after_an_outside_cancel_sends_no_goal(world):
    world.arrive = False
    clock = world.create_publisher(Clock, "/clock", 10)
    seconds = 100.5

    def spend(wall):
        end = time.monotonic() + wall
        world.until(lambda: time.monotonic() > end)

    def tick():
        nonlocal seconds
        seconds += 1.0
        clock.publish(Clock(clock=Time(sec=int(seconds), nanosec=500_000_000)))
        spend(0.5)

    world.until(lambda: clock.get_subscription_count() > 0)
    tick()
    _, result = start(world)
    spend(1.0)  # for the map and TF to arrive
    for _ in range(5):
        if not world.goals:
            tick()
    assert len(world.goals) == 1
    cancel = world.create_client(CancelGoal, "navigate_to_pose/_action/cancel_goal")
    world.until(cancel.service_is_ready)
    cancel.call_async(CancelGoal.Request())
    world.until(lambda: world.cancelled == 1)
    spend(1.0)  # for the result to reach the explorer
    tick()
    assert len(world.goals) == 1, "the due tick sent a new goal"
    tick()
    assert len(world.goals) == 2
    assert not result.done()


def test_an_unreachable_goal_is_given_up(world):
    world.fail = True
    start(world)
    world.until(lambda: len(world.goals) == 2)
    assert math.dist(world.goals[0][:2], world.goals[1][:2]) > 0.3


def test_a_goal_that_fails_while_the_pose_is_out_of_date_is_not_given_up(world):
    world.fail = True
    world.arrive = False
    world.lost_at = None
    # SLAM hangs from the first goal on; Nav2 refuses it for that reason alone.
    drive = world._follow

    def hang(handle):
        world.lost_at = world.lost_at or world.get_clock().now().to_msg()
        time.sleep(0.5)
        return drive(handle)

    world._follow = hang
    _, result = start(world)
    world.until(lambda: world.goals)
    watch = time.monotonic() + 2.0
    world.until(lambda: time.monotonic() > watch)
    assert len(world.goals) == 1, "a goal was sent without a pose to start from"
    world._follow = drive
    world.fail, world.lost_at = False, None
    world.until(lambda: len(world.goals) == 2)
    assert world.goals[1] == pytest.approx(world.goals[0], abs=0.05), "the target was blacklisted"
    assert not result.done()


# A costmap of 8 x 8 m round the robot at (1, 2), so that the frontier at 3.95 is too far at once.
@pytest.mark.parametrize("world", [{"window_margin": 2.0}], indirect=True)
def test_drives_to_a_far_goal_in_stages(world):
    window = room(8.0)
    window.info.width = window.info.height = 80
    window.info.origin.position.x, window.info.origin.position.y = -3.0, -2.0
    window.data = [0] * 6400
    world.costmap.publish(window)
    world.until(lambda: world.costmap.get_subscription_count() > 0)
    world.map = SimpleNamespace(publish=lambda _: None)  # the frontier stays where it is
    start(world)
    world.until(lambda: world.goals)
    assert world.goals[0][0] == pytest.approx(2.95, abs=0.15), "stops 2 m inside the window"
    window.info.origin.position.x = 0.0  # it moves with the robot
    world.costmap.publish(window)
    world.until(lambda: len(world.goals) > 1)
    assert world.goals[1][0] > 3.5, "then on to the frontier, which was not given up"


def test_chooses_again_when_the_robot_does_not_fit_where_it_drives_to(world):
    # A pallet seen only on the way: Nav2 would drive to the free spot nearest to it.
    world.arrive = False
    start(world)
    world.until(lambda: world.goals)
    x, y, _ = world.goals[0]
    costmap = room(6.0)
    costmap.data = [
        99 if math.dist((0.05 + 0.1 * i, 0.05 + 0.1 * j), (x, y)) < 0.4 else 0
        for j in range(40)
        for i in range(60)
    ]
    world.costmap.publish(costmap)
    world.until(lambda: len(world.goals) > 1)
    assert math.dist(world.goals[1][:2], (x, y)) > 0.3
    watch = time.monotonic() + 1.5
    world.until(lambda: time.monotonic() > watch)
    assert len(world.goals) == 2, "it stays with the new goal"


def test_a_new_goal_preempts_the_old_one(world):
    world.arrive = False
    _, first = start(world)
    world.until(lambda: world.goals)
    _, second = start(world)
    world.until(first.done)
    assert first.result().status == GoalStatus.STATUS_ABORTED
    world.until(lambda: world.cancelled == 1 and len(world.goals) == 2)
    assert not second.done()
    assert world.overlaps == 0, "a goal was sent while the last one was still being cancelled"


def test_turns_on_the_spot_before_giving_up(world):
    _, result = start(world)
    world.until(result.done)
    looks = world.goals[-3:]
    assert len({(round(x, 2), round(y, 2)) for x, y, _ in looks}) == 1, world.goals
    assert len({round(yaw, 1) for _, _, yaw in looks}) == 3


@pytest.mark.parametrize("world", [{"look_round": "true"}], indirect=True)
def test_looks_round_before_driving_off(world):
    start(world)
    world.until(lambda: len(world.goals) >= 4)
    looks, first = world.goals[:3], world.goals[3]
    assert all(goal[:2] == pytest.approx((1.0, 2.0), abs=0.05) for goal in looks)
    assert len({round(yaw, 1) for _, _, yaw in looks}) == 3
    assert math.dist(first[:2], (1.0, 2.0)) > 0.3


FLEET = {"robot": "robot_1"}


def another(world, **told):
    """What a second robot says of itself, once."""
    share = ExploreShare(robot="robot_2", exploring=True, position=Point(x=3.5, y=2.0), **told)
    world.others.publish(share)


@pytest.fixture
def fleet(world):
    world.shares = []
    world.others = world.create_publisher(ExploreShare, "fleet/others", 10)
    world.create_subscription(ExploreShare, "explore/share", world.shares.append, 10)
    return world


@pytest.mark.parametrize("world", [FLEET], indirect=True)
def test_tells_the_others_where_it_is_going_and_what_it_has_read(fleet):
    start(fleet)
    fleet.until(lambda: any(s.goal and s.exploring for s in fleet.shares))
    share = next(s for s in fleet.shares if s.goal)
    assert share.robot == "robot_1"
    assert (share.position.x, share.position.y) == pytest.approx((1.0, 2.0), abs=0.05)
    fleet.until(lambda: fleet.shares[-1].read)


@pytest.mark.parametrize("world", [{**FLEET, "inspect_with_camera": "false"}], indirect=True)
def test_waits_while_another_does_the_rest_and_goes_itself_when_that_one_falls_silent(fleet):
    goal = [Point(x=3.9, y=2.0)]  # at the only frontier
    another(fleet, goal=goal)
    fleet.until(lambda: fleet.others.get_subscription_count() > 0)
    timer = fleet.create_timer(0.2, lambda: another(fleet, goal=goal))
    time.sleep(0.5)
    fleet.until(lambda: fleet.shares)
    _, result = start(fleet)
    end = time.monotonic() + 7.0
    fleet.until(lambda: time.monotonic() > end)
    assert not fleet.goals and not result.done()
    timer.cancel()
    fleet.until(lambda: fleet.goals)
    fleet.until(result.done)
    assert result.result().result.complete


@pytest.mark.parametrize("world", [{**FLEET, "inspect_with_camera": "false"}], indirect=True)
def test_is_done_when_the_other_one_is(fleet):
    goal = [Point(x=3.9, y=2.0)]
    timer = fleet.create_timer(0.2, lambda: another(fleet, goal=goal))
    fleet.until(lambda: fleet.others.get_subscription_count() > 0)
    end = time.monotonic() + 1.0
    fleet.until(lambda: time.monotonic() > end)
    _, result = start(fleet)
    end = time.monotonic() + 2.0
    fleet.until(lambda: time.monotonic() > end)
    assert not result.done()
    fleet.map.publish(room(6.0))  # the other one has seen the rest
    timer.cancel()
    fleet.others.publish(ExploreShare(robot="robot_2", exploring=False))
    fleet.until(result.done)
    assert result.result().result.complete
