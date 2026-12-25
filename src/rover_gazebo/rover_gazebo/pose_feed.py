"""True poses of everything that moves, straight from the simulator."""

import time
from collections.abc import Callable

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

TOPIC = "/world/warehouse/dynamic_pose/info"


class PoseFeed:
    """Calls `callback` with every message, from a thread of gz-transport's own."""

    def __init__(self, callback: Callable[[Pose_V], None]):
        self._node = Node()
        self._node.subscribe(Pose_V, TOPIC, callback)

    def close(self) -> None:
        """Call before Python exits: a callback into a finished interpreter crashes the process."""
        self._node.unsubscribe(TOPIC)
        time.sleep(0.05)  # for one that has already begun
