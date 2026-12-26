"""Draws people, places, labelled goods and the arm's plan for RViz. Runs only beside it.

It also asks the controller to draw the paths it considers, which costs work and is off otherwise.
"""

from __future__ import annotations

import rclpy
from moveit_msgs.msg import DisplayTrajectory
from rcl_interfaces.srv import SetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import MarkerArray

from rover_interfaces.msg import InventoryItemArray, MissionStatus, PersonArray, PlaceArray
from rover_rviz import markers

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class Markers(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("markers", **kwargs)
        self._followed = 0
        people = self.create_publisher(MarkerArray, "rviz/people", 10)
        places = self.create_publisher(MarkerArray, "rviz/places", LATCHED)
        goods = self.create_publisher(MarkerArray, "rviz/goods", LATCHED)
        self.create_subscription(MissionStatus, "mission/status", self._on_status, LATCHED)
        self.create_subscription(
            PersonArray,
            "people/tracks",
            lambda msg: people.publish(markers.people(msg, self._followed)),
            10,
        )
        self.create_subscription(
            PlaceArray, "places", lambda msg: places.publish(markers.places(msg)), LATCHED
        )
        self.create_subscription(
            InventoryItemArray,
            "inventory/list",
            lambda msg: goods.publish(markers.items(msg)),
            LATCHED,
        )

        arm = self.create_publisher(MarkerArray, "rviz/arm_plan", LATCHED)
        self.create_subscription(
            DisplayTrajectory,
            "display_planned_path",
            lambda msg: arm.publish(markers.arm_plan(msg)),
            10,
        )
        self._controller = self.create_client(SetParameters, "controller_server/set_parameters")
        self._asking = self.create_timer(2.0, self._ask_for_candidates)

    def _ask_for_candidates(self) -> None:
        if not self._controller.service_is_ready():
            return
        show = Parameter("FollowPath.visualize", value=True).to_parameter_msg()
        answer = self._controller.call_async(SetParameters.Request(parameters=[show]))
        answer.add_done_callback(self._on_answer)

    def _on_answer(self, answer) -> None:
        # Refused until the controller has been configured.
        if answer.result().results[0].successful:
            self._asking.cancel()

    def _on_status(self, msg: MissionStatus) -> None:
        self._followed = msg.person


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = Markers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
