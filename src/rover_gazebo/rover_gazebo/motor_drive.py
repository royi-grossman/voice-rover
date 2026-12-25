"""Stands in for the watchdog of a motor controller: no command for half a second, wheels off.

Gazebo's DiffDrive holds the last velocity for ever, while the drives of a real robot stop when
their commands end. Without that, a robot whose collision monitor died drove on into a pallet.

This is part of the simulator and talks to Gazebo over gz-transport only. As a ROS node it was held
up with other nodes in one of six runs with a killed collision monitor, and stopped after 1.6 s.
"""

import signal
import threading
import time

from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node

TOPIC = "/sim/cmd_vel"  # from the ROS bridge to the wheels
TIMEOUT = 0.5  # s of wall time, as Nav2 paces its commands: 20 a second at any simulation speed
PERIOD = 0.05


class Watchdog:
    """Says once that the commands have ended while the wheels were turning."""

    def __init__(self, timeout: float):
        self.timeout = timeout
        self.last = 0.0
        self.moving = False

    def command(self, linear: float, angular: float, now: float) -> None:
        self.last = now
        self.moving = linear != 0.0 or angular != 0.0

    def expired(self, now: float) -> bool:
        if not self.moving or now - self.last < self.timeout:
            return False
        self.moving = False
        return True


def main() -> None:
    watchdog = Watchdog(TIMEOUT)
    node = Node()
    wheels = node.advertise(TOPIC, Twist)
    node.subscribe(
        Twist,
        TOPIC,
        lambda msg: watchdog.command(msg.linear.x, msg.angular.z, time.monotonic()),
    )
    stop = threading.Event()
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stop.set())
    while not stop.wait(PERIOD):
        if watchdog.expired(time.monotonic()):
            wheels.publish(Twist())
            print("[WARN] commands ended while driving: wheels stopped", flush=True)
    node.unsubscribe(TOPIC)  # a callback after the end of Python would crash it
