"""Operator: drives the robot by hand, through the velocity smoother and the collision monitor."""

from __future__ import annotations

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from rover_interfaces.msg import VoiceCommand
from rover_teleop import core

TAKEOVER = "manual driving"  # the transcript of the stop this node sends itself


class TeleopNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("teleop", **kwargs)
        self._manual = core.Manual()
        # The input of the velocity smoother, as the controller of Nav2 uses it.
        self._drive = self.create_publisher(Twist, "cmd_vel_nav", 10)
        self._command = self.create_publisher(VoiceCommand, "voice/command", 10)
        self.create_subscription(Twist, "cmd_vel_teleop", self._on_wish, 1)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10)
        # A hand on a key is real time, not the simulator's.
        self.create_timer(0.05, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_wish(self, msg: Twist) -> None:
        if self._manual.wish(msg.linear.x, msg.angular.z, time.monotonic()):
            # Whatever the robot was doing by itself ends first: two must not steer.
            stop = VoiceCommand(action=VoiceCommand.STOP, transcript=TAKEOVER, confidence=1.0)
            stop.header.stamp = self.get_clock().now().to_msg()
            self._command.publish(stop)

    def _on_command(self, msg: VoiceCommand) -> None:
        if msg.action == VoiceCommand.STOP and msg.transcript != TAKEOVER:
            self._manual.stop()

    def _tick(self) -> None:
        velocity = self._manual.command(time.monotonic())
        if velocity is not None:
            twist = Twist()
            twist.linear.x, twist.angular.z = velocity
            self._drive.publish(twist)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = TeleopNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
