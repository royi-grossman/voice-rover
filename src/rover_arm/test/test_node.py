"""The arm node as a ROS node."""

import rclpy

from rover_arm.node import ArmNode


def test_subscriptions_do_not_keep_the_executor_busy():
    # See ArmNode.create_subscription. The transform listener subscribes through the node as well.
    rclpy.init(domain_id=61)
    node = ArmNode()
    try:
        topics = {subscription.topic_name for subscription in node.subscriptions}
        assert {"/tf", "/joint_states", "/voice/command"} <= topics
        assert not [s.topic_name for s in node.subscriptions if s.event_handlers]
    finally:
        node.destroy_node()
        rclpy.shutdown()
