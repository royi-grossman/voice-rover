import math
import time

import pytest
import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from rover_benchmark import nav_check
from rover_benchmark.nav_check import NavCheck


class Check(Node):
    """The driving part of a NavCheck, without a simulator."""

    navigate, accepted, begun = NavCheck.navigate, NavCheck.accepted, NavCheck.begun

    def __init__(self):
        super().__init__("check")
        self.layout = {"start": {"x": 0.0, "y": 0.0, "yaw": 0.0}}
        self.truth, self.driven, self.clearance = (0.0, 0.0, 0.0), 0.0, (math.inf, "")
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")

    def now(self):
        return time.monotonic()

    def localisation_error(self):
        return 0.0

    def spin_until(self, condition, timeout):
        end = time.monotonic() + timeout
        while not condition() and time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.05)
        return bool(condition())


class Nav2(Node):
    """Loses the first goals: accepts them, says nothing, and ends each when the next one comes."""

    def __init__(self, silent: int):
        super().__init__("nav2")
        self.silent, self.goals = silent, 0
        ActionServer(
            self, NavigateToPose, "navigate_to_pose", self.drive,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )  # fmt: skip

    def drive(self, handle):
        self.goals += 1
        mine = self.goals
        if mine <= self.silent:
            while mine == self.goals and rclpy.ok():
                time.sleep(0.02)
            handle.canceled() if handle.is_cancel_requested else handle.abort()
            return NavigateToPose.Result()
        for _ in range(20):
            handle.publish_feedback(NavigateToPose.Feedback())
            time.sleep(0.05)
        handle.succeed()
        return NavigateToPose.Result()


@pytest.mark.parametrize(
    ("silent", "status", "again"), [(0, "succeeded", 0), (2, "succeeded", 2), (9, "timeout", 2)]
)
def test_a_goal_that_nav2_lost_is_sent_again_twice_at_most(monkeypatch, silent, status, again):
    monkeypatch.setattr(nav_check, "SILENT", 0.4)
    monkeypatch.setattr(nav_check, "GOAL_TIMEOUT", 4.0)
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=6)
    check, nav2 = Check(), Nav2(silent)
    for node in (check, nav2):
        executor.add_node(node)
    try:
        assert check.client.wait_for_server(timeout_sec=10)
        leg = check.navigate(1.0, 0.0, 0.0)
        assert (leg["status"], leg["sent_again"], nav2.goals) == (status, again, again + 1)
    finally:
        nav2.goals += 1  # lets go of the last one
        executor.shutdown(timeout_sec=5.0)
        rclpy.shutdown()
