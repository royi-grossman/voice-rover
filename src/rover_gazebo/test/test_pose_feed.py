import time

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

from rover_gazebo.pose_feed import TOPIC, PoseFeed


def test_nothing_arrives_after_closing():
    """A callback after that would reach a Python that has ended, which crashes the process."""
    heard = []
    feed = PoseFeed(heard.append)
    publisher = Node().advertise(TOPIC, Pose_V)
    message = Pose_V()
    message.pose.add().name = "rover"

    def publish(until, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and not until():
            publisher.publish(message)
            time.sleep(0.001)

    publish(lambda: len(heard) > 10, 20)
    assert len(heard) > 10
    feed.close()
    count = len(heard)
    publish(lambda: False, 0.3)
    assert len(heard) == count
