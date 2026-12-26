"""Operator: drives the robot by hand.

The wish goes to Nav2's AssistedTeleop behaviour, which checks it against the local costmap, and
from there through the velocity smoother and the collision monitor like every other velocity.
"""

from __future__ import annotations

import time

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist
from nav2_msgs.action import AssistedTeleop
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from rover_interfaces.msg import VoiceCommand
from rover_teleop import core

TAKEOVER = "manual driving"  # the transcript of the stop this node sends itself
YIELD = 0.5  # s for what the robot was doing to end, before the behaviour is asked for


class TeleopNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("teleop", **kwargs)
        self._manual = core.Manual()
        self._assist = ActionClient(self, AssistedTeleop, "assisted_teleop")
        self._goal = None  # future of the running behaviour's goal
        self._since = 0.0
        self._drive = self.create_publisher(Twist, "cmd_vel_teleop", 10)
        self._command = self.create_publisher(VoiceCommand, "voice/command", 10)
        self.create_subscription(Twist, "teleop/wish", self._on_wish, 1)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10)
        # A hand on a key is real time, not the simulator's.
        self.create_timer(0.05, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_wish(self, msg: Twist) -> None:
        if self._manual.wish(msg.linear.x, msg.angular.z, time.monotonic()):
            # Whatever the robot was doing by itself ends first: two must not steer.
            stop = VoiceCommand(action=VoiceCommand.STOP, transcript=TAKEOVER, confidence=1.0)
            stop.header.stamp = self.get_clock().now().to_msg()
            self._command.publish(stop)
            self._since = time.monotonic()

    def _on_command(self, msg: VoiceCommand) -> None:
        if msg.action == VoiceCommand.STOP and msg.transcript != TAKEOVER:
            self._manual.stop()

    def _tick(self) -> None:
        now = time.monotonic()
        velocity = self._manual.command(now)
        if velocity is None:
            self._end()
            return
        if self._goal is None and any(velocity) and now - self._since >= YIELD:
            if self._assist.server_is_ready():
                goal = AssistedTeleop.Goal(time_allowance=Duration(sec=3600))
                self._goal = self._assist.send_goal_async(goal)
        twist = Twist()
        twist.linear.x, twist.angular.z = velocity
        self._drive.publish(twist)

    def _end(self) -> None:
        goal = self._goal
        if goal is not None and goal.done():
            if goal.result().accepted:
                goal.result().cancel_goal_async()
            self._goal = None


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = TeleopNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
