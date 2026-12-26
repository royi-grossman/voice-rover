"""Keeps spoken orders with their times and gives them to the mission when they are due."""

from __future__ import annotations

import os
import time
from pathlib import Path

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from rover_interfaces.msg import VoiceCommand
from rover_schedule import core


class ScheduleNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("schedule", **kwargs)
        default = os.environ.get("ROVER_SCHEDULE_FILE", "~/.ros/rover_schedule.json")
        path = Path(self.declare_parameter("file", default).value).expanduser()
        self._schedule = core.Schedule(path)
        self._say = self.create_publisher(String, "voice/say", 10)
        self._order = self.create_publisher(String, "voice/text_in", 10)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10)
        # "Eight o'clock" is the clock on the wall, not the simulator's.
        self.create_timer(1.0, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_command(self, msg: VoiceCommand) -> None:
        if msg.action == VoiceCommand.STOP:
            said = self._schedule.stopped()
        elif msg.action == VoiceCommand.SCHEDULE:
            said = self._schedule.request(msg.item, msg.place, time.time())
        else:
            return
        self._speak(said)

    def _speak(self, said: str) -> None:
        if said:
            self.get_logger().info(said)
            self._say.publish(String(data=said))

    def _tick(self) -> None:
        say, start = self._schedule.tick(time.time())
        for said in say:
            self._speak(said)
        for order in start:
            self.get_logger().info(f"carrying out: {order}")
            self._order.publish(String(data=order))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ScheduleNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
