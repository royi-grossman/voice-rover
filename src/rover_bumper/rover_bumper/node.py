"""Stops and backs off when the robot pushes against something it cannot see, such as glass.

The lidar's picture does not change although /cmd_vel tells the wheels to drive: then this node says
"stop" for the robot, backs half a metre through the smoother and the collision monitor, and marks
the spot as a keep-out zone, so that the next route goes round it.
"""

from __future__ import annotations

import math
import time
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from rover_blackbox.core import Stall
from rover_bumper import core
from rover_interfaces.msg import PersonArray, VoiceCommand, Zone, ZoneRequest

MINE = "bumper"  # transcript of the stop this node gives


class Bumper(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("bumper", **kwargs)
        self._stall = Stall()
        self._stall.SPEED = core.SPEED
        self._reaction = core.Reaction()
        # Where the robot was: the pose of a second ago is where it began to push. Since then the
        # spinning wheels have made it believe it moved on.
        self._poses: deque[tuple[float, tuple[float, float, float]]] = deque()
        self._speed = 0.0
        self._commands = self.create_publisher(VoiceCommand, "voice/command", 10)
        self._say = self.create_publisher(String, "voice/say", 10)
        self._drive = self.create_publisher(Twist, "cmd_vel_nav", 10)
        self._zones = self.create_publisher(ZoneRequest, "zones/request", 10)
        self.create_subscription(Twist, "cmd_vel", self._on_wheels, 10)
        self.create_subscription(LaserScan, "scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(PersonArray, "people/tracks", self._on_pose, 10)
        self.create_subscription(VoiceCommand, "voice/command", self._on_command, 10)
        self.create_timer(0.1, self._tick)

    def _on_wheels(self, msg: Twist) -> None:
        self._speed = msg.linear.x
        self._stall.command(msg.linear.x, time.monotonic())

    def _on_pose(self, msg: PersonArray) -> None:
        q = msg.robot.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)
        now = time.monotonic()
        self._poses.append((now, (msg.robot.position.x, msg.robot.position.y, yaw)))
        while len(self._poses) > 1 and self._poses[1][0] <= now - self._stall.SPAN:
            self._poses.popleft()

    def _on_scan(self, msg: LaserScan) -> None:
        pushing = self._stall.scan(msg.ranges, time.monotonic())
        began = self._poses[0][1] if self._poses else None
        if pushing and self._speed > 0 and self._reaction.bumped(time.monotonic(), began):
            self.get_logger().warning("pushing against something unseen")
            self._commands.publish(
                VoiceCommand(action=VoiceCommand.STOP, transcript=MINE, confidence=1.0)
            )
            self._say.publish(String(data="I've run into something I can't see. Backing off."))

    def _on_command(self, msg: VoiceCommand) -> None:
        if msg.action == VoiceCommand.STOP and msg.transcript != MINE:
            self._reaction.cancel()

    def _tick(self) -> None:
        speed, keep_out = self._reaction.step(time.monotonic())
        if speed is not None:
            move = Twist()
            move.linear.x = speed
            self._drive.publish(move)
        if keep_out:
            zone = Zone(kind=Zone.KEEPOUT)
            zone.min.x, zone.min.y, zone.max.x, zone.max.y = keep_out
            self._zones.publish(ZoneRequest(op=ZoneRequest.ADD, zone=zone))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Bumper()
    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
