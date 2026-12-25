"""Records a run when asked to.

/record/request (std_msgs/Bool) starts and stops it; /record/status (std_msgs/String, latched)
names the run being recorded and is empty while nothing is.
"""

import os
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from rover_replay.core import Recording


class RecorderNode(Node):
    def __init__(self):
        super().__init__("recorder")
        folder = self.declare_parameter("folder", os.environ.get("ROVER_BAG_DIR", "out/bags"))
        minutes = self.declare_parameter("max_minutes", 10.0)
        self.recording = Recording(Path(folder.value), minutes.value * 60.0)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, "record/status", latched)
        self.create_subscription(Bool, "record/request", self.requested, 10)
        self.create_timer(1.0, self.watch)
        self.publish()

    def publish(self):
        self.status.publish(String(data=self.recording.name))

    def requested(self, msg):
        if msg.data:
            name = self.recording.start()
            self.get_logger().info(f"recording {self.recording.folder / name}")
        else:
            self.recording.stop()
            self.get_logger().info("recording stopped")
        self.publish()

    def watch(self):
        why = self.recording.check()
        if why:
            self.get_logger().warning(f"recording stopped: {why}")
            self.publish()


def main(args=None):
    rclpy.init(args=args)
    node = RecorderNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.recording.stop()
        node.destroy_node()
        rclpy.try_shutdown()
