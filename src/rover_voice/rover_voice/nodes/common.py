"""QoS profiles and message conversion shared by the voice nodes."""

from __future__ import annotations

import array
import queue
import threading
from collections.abc import Callable
from typing import Generic, TypeVar

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from rover_interfaces.msg import AudioChunk
from rover_voice.audio import Pcm

AUDIO_QOS = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
LATCHED_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# Marks a STOP published by the keyword spotter, so that the same word is not reported twice.
SPOTTER_TRANSCRIPT = "<stop keyword>"

Item = TypeVar("Item")


def audio_message(node: Node, pcm: Pcm, rate: int, last: bool) -> AudioChunk:
    message = AudioChunk()
    message.header.stamp = node.get_clock().now().to_msg()
    message.sample_rate = rate
    message.last = last
    message.samples = array.array("h", np.ascontiguousarray(pcm, dtype=np.int16).tobytes())
    return message


def message_pcm(message: AudioChunk) -> Pcm:
    return np.asarray(message.samples, dtype=np.int16)


class Worker(Generic[Item]):
    """Runs slow work (model inference) off the executor thread, one item at a time, in order."""

    def __init__(self, node: Node, handle: Callable[[Item], None]) -> None:
        self._node = node
        self._handle = handle
        self._queue: queue.Queue[Item | None] = queue.Queue()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def put(self, item: Item) -> None:
        self._queue.put(item)

    def close(self) -> None:
        self._queue.put(None)
        self._thread.join(timeout=10.0)

    def _run(self) -> None:
        while (item := self._queue.get()) is not None:
            try:
                self._handle(item)
            except Exception as error:  # one bad input must not silence the robot for good
                self._node.get_logger().error(f"processing failed: {error!r}")


def spin(factory: Callable[[], Node], args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = factory()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
