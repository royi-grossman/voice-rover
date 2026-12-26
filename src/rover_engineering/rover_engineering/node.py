"""What the robot perceives and considers, packed for the engineering view of the console.

Costs nothing while nobody watches: only then does it listen to anything, and only then does Nav2's
controller publish the motions it considers, which it does as one marker for every point.
"""

from __future__ import annotations

import time

import numpy as np
import rclpy
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Path
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, LaserScan
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

from rover_engineering import core
from rover_interfaces.msg import EngineeringView, PersonArray

BASE = "base_footprint"
PERIOD = 0.2  # s, wall
MOST = 80  # candidates
FRESH = 0.7  # s of simulated time a set of candidates is shown
STREAMS = (
    ("lidar", LaserScan, "scan", qos_profile_sensor_data),
    ("camera", CameraInfo, "camera/camera_info", qos_profile_sensor_data),
    ("signs", AprilTagDetectionArray, "detections", qos_profile_sensor_data),
    ("people", PersonArray, "people/tracks", 5),
    ("costmap", OccupancyGrid, "local_costmap/costmap", 1),
    ("path", Path, "plan", 1),
)


class EngineeringNode(Node):
    def __init__(self) -> None:
        super().__init__("engineering")
        self._points = self.declare_parameter("points_per_candidate", 10).value
        self._parents: dict = {}
        self._watching: list = []
        latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TFMessage, "tf_static", self._on_fixed, latched)
        self._view = self.create_publisher(EngineeringView, "engineering/view", 1)
        self._controller = self.create_client(SetParameters, "controller_server/set_parameters")
        self.create_timer(1.0, self._look_for_viewers)
        self._forget()

    def _forget(self) -> None:
        self._now = 0.0
        self._clocks: list[tuple[float, float]] = []
        self._streams = {name: core.Stream() for name, *_ in STREAMS}
        self._camera: CameraInfo | None = None
        self._markers: bytes | None = None
        self._arrived = 0.0
        self._candidates = ("", 0.0, np.zeros((0, 2)), np.zeros((0, 2)))
        self._wanted = self._sent = (0.0, 0.0)

    # -- only while somebody watches ------------------------------------------------------------

    def _look_for_viewers(self) -> None:
        wanted = self._view.get_subscription_count() > 0
        if wanted and not self._watching:
            self._begin()
        elif not wanted and self._watching:
            self.end()

    def _begin(self) -> None:
        self._forget()
        listen = self.create_subscription
        self._watching = [
            listen(Clock, "clock", self._on_clock, qos_profile_sensor_data),
            listen(MarkerArray, "trajectories", self._on_markers, 1, raw=True),
            listen(Twist, "cmd_vel_nav", self._on_wanted, 5),
            listen(Twist, "cmd_vel", self._on_sent, 5),
            listen(CameraInfo, "camera/camera_info", self._on_camera, qos_profile_sensor_data),
        ]
        for name, kind, topic, qos in STREAMS:
            stream = self._streams[name]
            self._watching.append(
                listen(kind, topic, lambda raw, s=stream: s.add(core.stamp_of(raw)), qos, raw=True)
            )
        self._timer = self.create_timer(PERIOD, self._publish)
        self._show_candidates(True)
        self.get_logger().info("somebody watches")

    def end(self) -> None:
        if not self._watching:
            return
        self._show_candidates(False)
        self.destroy_timer(self._timer)
        for subscription in self._watching:
            self.destroy_subscription(subscription)
        self._watching = []
        self.get_logger().info("nobody watches")

    def _show_candidates(self, on: bool) -> None:
        if not self._controller.service_is_ready():
            return
        value = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=on)
        parameter = Parameter(name="FollowPath.visualize", value=value)
        self._controller.call_async(SetParameters.Request(parameters=[parameter]))

    # -- inputs ---------------------------------------------------------------------------------

    def _on_fixed(self, msg: TFMessage) -> None:
        for link in msg.transforms:
            q, t = link.transform.rotation, link.transform.translation
            self._parents[link.child_frame_id] = (
                link.header.frame_id,
                core.rotation(q.x, q.y, q.z, q.w),
                np.array([t.x, t.y, t.z]),
            )

    def _on_clock(self, msg: Clock) -> None:
        self._now = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_camera(self, msg: CameraInfo) -> None:
        self._camera = msg

    def _on_markers(self, raw: bytes) -> None:
        # Unpacked when it is needed: thousands of objects. Nav2 leaves their time stamps at zero.
        self._markers, self._arrived = raw, self._now

    def _on_wanted(self, msg: Twist) -> None:
        self._wanted = (msg.linear.x, msg.angular.z)

    def _on_sent(self, msg: Twist) -> None:
        self._sent = (msg.linear.x, msg.angular.z)

    # -- output ---------------------------------------------------------------------------------

    def _unpack(self) -> None:
        raw, self._markers = self._markers, None
        if raw is None:
            return
        considered, chosen, frame = [], [], ""
        for marker in deserialize_message(raw, MarkerArray).markers:
            if not marker.header.frame_id:
                continue
            frame = marker.header.frame_id
            points = marker.points or [marker.pose.position]
            into = chosen if marker.ns.startswith("Optimal") else considered
            into.extend((p.x, p.y) for p in points)
        self._candidates = (
            frame,
            self._arrived,
            np.array(considered).reshape(-1, 2),
            np.array(chosen).reshape(-1, 2),
        )

    def _publish(self) -> None:
        self._unpack()
        view = EngineeringView()
        frame, arrived, considered, chosen = self._candidates
        if frame and self._now - arrived < FRESH:
            motions = core.spread(core.split(considered, self._points), MOST)
            view.points = self._points
            view.candidates = motions.astype(np.float32).ravel().tolist()
            view.chosen = chosen.astype(np.float32).ravel().tolist()
        view.header.frame_id = frame or BASE
        view.header.stamp.sec = int(self._now)
        view.header.stamp.nanosec = int(self._now % 1 * 1e9)
        view.wanted_speed, view.wanted_turn = self._wanted
        view.sent_speed, view.sent_turn = self._sent
        for name, stream in self._streams.items():
            view.streams.append(name)
            view.rates.append(stream.rate(self._now))
            view.ages.append(stream.age(self._now))
        self._clocks = [*self._clocks[-15:], (time.monotonic(), self._now)]
        (wall, sim), (wall_now, sim_now) = self._clocks[0], self._clocks[-1]
        view.real_time_factor = (sim_now - sim) / max(wall_now - wall, 1e-3)
        if self._camera:
            pose = core.chain(self._parents, self._camera.header.frame_id, BASE)
            if pose:
                view.projection = core.projection(self._camera.k, *pose).ravel().tolist()
        self._view.publish(view)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = EngineeringNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
